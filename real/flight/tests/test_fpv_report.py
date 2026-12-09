#!/usr/bin/env python3
"""Анализатор лога fpv_report.py: считает ли он то, что обещает.

Лог собирается синтетически, с ЗАРАНЕЕ ИЗВЕСТНЫМИ ответами: отклик в 0.05°/мкс,
время выхода 0.5 с, перерегулирование 20%, асимметрия минуса 25%.

Запуск: py -3 -m pytest real/flight/tests/test_fpv_report.py -q
"""

import io
import os
import shutil
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ardupilot"))

import fpv_report  # noqa: E402

HEAD = (
    "t_s,t_unix,kto,blok,rezhim,sw,rc_age,rc_ok,echo,thr_in,"
    "ovr_roll,ovr_pitch,ovr_thr,ovr_yaw,"
    "roll_deg,pitch_deg,tilt_deg,rate_dps,alt,volts,"
    "out1,out2,out3,out4,faza"
)

BASE = 1500
K = 0.05  # °/мкс — то, что анализатор обязан найти в данных
T90 = 0.5  # с — время выхода
OVER = 0.20  # перерегулирование 20%
ASYM = 0.75  # отклик на минус слабее плюса на 25%

_passed = 0
_failed = 0


def check(name, condition, detail=""):
    global _passed, _failed
    if condition:
        _passed += 1
    else:
        _failed += 1
        print("  FAIL: %s%s" % (name, " — %s" % detail if detail else ""))


def near(a, b, tol):
    return a is not None and abs(a - b) <= tol


def response(t, target):
    """Разгон до 90% за T90, площадка перерегулирования, затем установившееся."""
    if t < T90:
        return target * 0.9 * t / T90
    if t < T90 * 2:
        return target * (1.0 + OVER)
    return target


def make_log(path, hz=20.0):
    """Упражнение «тангаж»: ровно -> плюс -> ровно -> минус -> ровно."""
    dt = 1.0 / hz
    rows = []
    t = 0.0

    def add(kto, sw, cmd_pitch, pitch, faza, echo="", blok=0):
        rows.append(
            "%.2f,%.3f,%s,%d,%s,%d,0.02,1,%s,1500,%s,%s,%s,%s,"
            "0.0,%.3f,0.0,0.0,40.0,24.00,1500,1500,1500,1500,%s"
            % (
                t,
                1e9 + t,
                kto,
                blok,
                "ALT_HOLD",
                sw,
                echo,
                "" if cmd_pitch is None else BASE,
                "" if cmd_pitch is None else cmd_pitch,
                "" if cmd_pitch is None else BASE,
                "" if cmd_pitch is None else BASE,
                pitch,
                faza,
            )
        )

    for _ in range(int(2.0 * hz)):  # пилот рулит
        add("pilot", 1000, None, 0.0, "")
        t += dt
    for _ in range(int(2.0 * hz)):  # ровно
        add("pi", 1900, BASE, 0.0, "ровно", echo=1)
        t += dt
    t_ph = 0.0
    for _ in range(int(3.0 * hz)):  # тангаж +60 мкс
        add("pi", 1900, BASE + 60, response(t_ph, 60 * K), "тангаж +", echo=1)
        t += dt
        t_ph += dt
    for _ in range(int(2.0 * hz)):  # ровно
        add("pi", 1900, BASE, 0.0, "ровно", echo=1)
        t += dt
    t_ph = 0.0
    for _ in range(int(3.0 * hz)):  # тангаж -60 мкс, отклик слабее
        add("pi", 1900, BASE - 60, response(t_ph, -60 * K * ASYM), "тангаж -", echo=1)
        t += dt
        t_ph += dt
    for _ in range(int(2.0 * hz)):  # пилот забрал
        add("pilot", 1000, None, 0.0, "")
        t += dt
    with io.open(path, "w", encoding="utf-8") as f:
        f.write(HEAD + "\n" + "\n".join(rows) + "\n")
    return path


def run():
    global _passed, _failed
    _passed = 0
    _failed = 0
    tmp = tempfile.mkdtemp(prefix="fpv_report_")
    try:
        _run(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def _run(tmp):
    path = make_log(os.path.join(tmp, "fpv_0001.csv"))
    rows = fpv_report.read(path)
    check("лог прочитан", len(rows) > 100, str(len(rows)))

    eps = fpv_report.episodes(rows)
    check("владение Pi найдено ровно одно", len(eps) == 1, str(len(eps)))
    ep = eps[0]
    check(
        "ось определена как тангаж",
        fpv_report.moved_axis(ep)[2] == "тангаж",
        str(fpv_report.moved_axis(ep)),
    )

    ph = fpv_report.phases(ep)
    names = [n for n, _ in ph]
    check(
        "фазы разобраны по порядку",
        names == ["ровно", "тангаж +", "ровно", "тангаж -"],
        str(names),
    )

    plus = fpv_report.step(ph[0][1], ph[1][1], "ovr_pitch", "pitch_deg")
    check("ступенька + разобрана", plus is not None)
    check("команда ступеньки + = +60 мкс", near(plus["d_cmd"], 60, 0.1), str(plus["d_cmd"]))
    check(
        "отклик + = 3.0° (60 мкс * 0.05)",
        near(plus["d_ang"], 3.0, 0.05),
        str(plus["d_ang"]),
    )
    check(
        "коэффициент найден: 0.05 °/мкс",
        near(plus["per_us"], K, 0.002),
        str(plus["per_us"]),
    )
    check("время выхода 90%% = 0.5 с", near(plus["t90"], T90, 0.1), str(plus["t90"]))
    check(
        "перерегулирование = 20%%",
        near(plus["over"], 20.0, 3.0),
        str(plus["over"]),
    )
    check(
        "установившаяся дрожь около нуля",
        plus["ripple"] < 0.05,
        str(plus["ripple"]),
    )

    minus = fpv_report.step(ph[2][1], ph[3][1], "ovr_pitch", "pitch_deg")
    check("ступенька - разобрана", minus is not None)
    check(
        "команда ступеньки - = -60 мкс",
        near(minus["d_cmd"], -60, 0.1),
        str(minus["d_cmd"]),
    )
    check(
        "отклик - слабее плюса на 25%",
        near(abs(minus["per_us"]) / plus["per_us"], ASYM, 0.02),
        str(abs(minus["per_us"]) / plus["per_us"]),
    )
    check(
        "знак отклика сохранён (плюс -> плюс, минус -> минус)",
        plus["per_us"] > 0 and minus["per_us"] > 0,
        "%s / %s" % (plus["per_us"], minus["per_us"]),
    )

    take, give = fpv_report.latency(rows, 1700, 1600)
    check("задержка «взять» посчитана один раз", len(take) == 1, str(take))
    check("задержка «отдать» посчитана один раз", len(give) == 1, str(give))
    check(
        "задержка укладывается в один оборот цикла (50 мс)",
        take and take[0] <= 50 and give[0] <= 50,
        str((take, give)),
    )

    mt = fpv_report.motors(ep)
    check(
        "статистика выходов посчитана",
        mt is not None and mt["n"] > 100,
        str(mt and mt["n"]),
    )

    # Отчёт целиком не должен падать ни без порогов, ни с ними.
    class A:
        sw_hi, sw_lo = 1700, 1600
        t90 = overshoot = ripple = asym = alt = latency = None

    out = io.StringIO()
    stdout, sys.stdout = sys.stdout, out
    try:
        fpv_report.report(rows, A())
        A.t90, A.overshoot, A.asym = 0.4, 10.0, 10.0
        fpv_report.report(rows, A())
    finally:
        sys.stdout = stdout
    text = out.getvalue()
    check(
        "без порогов сказано, что вердикта нет",
        "Пороги приёмки не заданы" in text,
        text[-200:],
    )
    check("с порогами вердикт выносится", "НЕ ПРОШЛО" in text, text[-400:])
    check("измеренный знак напечатан явно", "ЗНАК:" in text, text[-400:])
    check(
        "симметрия +/- и расхождение напечатаны явно",
        "симметрия +/-:" in text and "расхождение 13%" in text,
        text[-400:],
    )

    # Лог, где подмена не подтверждалась эхом, обязан быть виден сразу.
    bad = os.path.join(tmp, "fpv_0002.csv")
    with io.open(path, encoding="utf-8") as f:
        data = f.read().replace(",1,1500,1500", ",0,1500,1500")
    with io.open(bad, "w", encoding="utf-8") as f:
        f.write(data)
    out = io.StringIO()
    stdout, sys.stdout = sys.stdout, out
    try:
        fpv_report.report(fpv_report.read(bad), A())
    finally:
        sys.stdout = stdout
    check(
        "лог без подтверждения подмены помечен красным",
        "не подтверждалась эхом" in out.getvalue(),
        out.getvalue()[:300],
    )

    print(
        "test_fpv_report: %s (%d проверок)"
        % ("PASS" if not _failed else "FAIL", _passed + _failed)
    )
    assert not _failed, "%d проверок провалено" % _failed


def test_run():
    """Точка входа для pytest: проверки живут в run() на голых assert."""
    run()


def _make_shelf_log(path, *, ceiling_hit=False, bad_rpy=False):
    """Синтетический лог `--do shelf`: 2 паузы, опционально потолок и проброс 0 на стики пилота."""
    rows = []
    t = 0.0
    dt = 0.1

    def add(kto, alt, thr, faza, roll=1500, pitch=1500, yaw=1500, echo=1):
        nonlocal t
        rows.append(
            "%.2f,%.3f,%s,0,ALT_HOLD,%d,0.02,1,%s,1499,%s,%s,%s,%s,"
            "0.0,0.0,0.0,0.0,%.2f,24.20,1450,1450,1450,1450,%s"
            % (
                t,
                1700000000.0 + t,
                kto,
                1900 if kto == "pi" else 1000,
                "" if kto == "pilot" else echo,
                "" if kto == "pilot" else roll,
                "" if kto == "pilot" else pitch,
                "" if kto == "pilot" else thr,
                "" if kto == "pilot" else yaw,
                alt,
                faza,
            )
        )
        t += dt

    for _ in range(5):
        add("pilot", 0.50, 1499, "")
    # Подъём 0.5 -> 1.2
    for i in range(7):
        add("pi", 0.50 + i * 0.1, 1680, "стеллаж: подъём", roll=(0 if bad_rpy and i == 3 else 1500))
    # Пауза 1: 0.5 с (5 строк)
    for _ in range(5):
        add("pi", 1.20, 1499, "стеллаж: пауза (штрихкод)")
    # Подъём 1.2 -> 2.0
    for i in range(8):
        add("pi", 1.20 + i * 0.1, 1680, "стеллаж: подъём")
    # Пауза 2: 0.7 с (7 строк)
    for _ in range(7):
        add("pi", 2.00, 1499, "стеллаж: пауза (штрихкод)")
    # Верх / потолок
    if ceiling_hit:
        add("pi", 3.05, 1330, "стеллаж: потолок -> спуск")
    else:
        for _ in range(5):
            add("pi", 2.50, 1499, "стеллаж: верх")
    # Спуск 2.5 -> 0.55
    for i in range(10):
        add("pi", 2.50 - i * 0.2, 1330, "стеллаж: спуск")
    for _ in range(4):
        add("pi", 0.55, 1499, "стеллаж: завершён (вис)")
    for _ in range(3):
        add("pilot", 0.55, 1499, "")

    with io.open(path, "w", encoding="utf-8") as f:
        f.write(HEAD + "\n" + "\n".join(rows) + "\n")
    return path


def test_shelf_episode_report_ok(tmp_path):
    path = _make_shelf_log(str(tmp_path / "fpv_shelf_ok.csv"), ceiling_hit=False, bad_rpy=False)
    rows = fpv_report.read(path)
    eps = fpv_report.episodes(rows)
    assert len(eps) == 1
    assert fpv_report.is_shelf_episode(eps[0])
    sh = fpv_report.shelf_summary(eps[0])
    assert abs(sh["alt_start"] - 0.50) < 0.01
    assert abs(sh["alt_max"] - 2.50) < 0.01
    assert abs(sh["alt_end"] - 0.55) < 0.01
    assert sh["pause_count"] == 2
    assert abs(sh["pause_dur_s"] - 1.2) < 0.15
    assert sh["ceiling_hit"] is False
    assert sh["rpy_violations"] == 0

    class A:
        sw_hi, sw_lo = 1700, 1600
        t90 = overshoot = ripple = asym = alt = latency = None

    out = io.StringIO()
    stdout, sys.stdout = sys.stdout, out
    try:
        fpv_report.report(rows, A())
    finally:
        sys.stdout = stdout
    text = out.getvalue()
    assert "стеллаж (--do shelf)" in text
    assert "паузы по штрихкоду: 2" in text
    assert "жёсткий потолок: не срабатывал" in text
    assert "полный перехват RPY (стики пилота отключены): OK" in text
    assert "НАРУШЕН" not in text


def test_shelf_episode_report_ceiling_and_rpy_violation(tmp_path):
    path = _make_shelf_log(str(tmp_path / "fpv_shelf_bad.csv"), ceiling_hit=True, bad_rpy=True)
    rows = fpv_report.read(path)
    eps = fpv_report.episodes(rows)
    sh = fpv_report.shelf_summary(eps[0])
    assert sh["ceiling_hit"] is True
    assert sh["rpy_violations"] == 1
    assert sh["alt_max"] >= 3.0

    class A:
        sw_hi, sw_lo = 1700, 1600
        t90 = overshoot = ripple = asym = alt = latency = None

    out = io.StringIO()
    stdout, sys.stdout = sys.stdout, out
    try:
        fpv_report.report(rows, A())
    finally:
        sys.stdout = stdout
    text = out.getvalue()
    assert "жёсткий потолок: ⚠️ СРАБАТЫВАЛ" in text
    assert "🔴 НАРУШЕН полный перехват RPY" in text


if __name__ == "__main__":
    run()
