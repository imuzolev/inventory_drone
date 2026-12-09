#!/usr/bin/env python3
"""Разбор лога fpv_handoff.py: числа вместо «вроде нормально летело».

    python3 fpv_report.py real/flight/logs/fpv_0001.csv
    python3 fpv_report.py real/flight/logs/fpv_0001.csv --t90 1.5 --overshoot 30

Перенесено из `interceptor_sling/perehvat/tools/ardupilot/fpv_report.py`.
"""
import argparse
import csv
import io
import sys

AXES = (
    ("ovr_roll", "roll_deg", "крен"),
    ("ovr_pitch", "pitch_deg", "тангаж"),
    ("ovr_thr", "alt", "газ/высота"),
)


def read(path):
    with io.open(path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print("пустой лог: %s" % path)
        sys.exit(1)
    for r in rows:
        for k, v in list(r.items()):
            if v in ("", None, "None"):
                r[k] = None
            else:
                try:
                    r[k] = float(v)
                except (TypeError, ValueError):
                    pass
    return rows


def episodes(rows):
    """Куски лога, где управлял Pi. Одно владение = одно упражнение."""
    out, cur = [], []
    for r in rows:
        if r["kto"] == "pi":
            cur.append(r)
        elif cur:
            out.append(cur)
            cur = []
    if cur:
        out.append(cur)
    return out


def phases(ep):
    """Фазы упражнения подряд: [(имя, строки)]."""
    out = []
    for r in ep:
        name = r["faza"]
        if not out or out[-1][0] != name:
            out.append((name, [r]))
        else:
            out[-1][1].append(r)
    return out


def moved_axis(ep):
    """Какая ось командовалась в этом владении (по разбросу команды)."""
    best, span = None, 0
    for cmd, fact, label in AXES:
        vals = [r[cmd] for r in ep if isinstance(r[cmd], float)]
        if len(vals) > 2 and max(vals) - min(vals) > span:
            best, span = (cmd, fact, label), max(vals) - min(vals)
    return best


def step(before, during, cmd, fact):
    """Метрики одной ступеньки относительно предыдущей ровной фазы."""
    if len(during) < 5 or not before:
        return None
    c0 = before[-1][cmd]
    c1 = during[len(during) // 2][cmd]
    if not isinstance(c0, float) or not isinstance(c1, float) or abs(c1 - c0) < 5:
        return None
    a0 = before[-1][fact]
    if not isinstance(a0, float):
        return None
    tail = [r for r in during[int(len(during) * 0.7):] if isinstance(r[fact], float)]
    if not tail:
        return None
    a_end = sum(r[fact] for r in tail) / len(tail)
    d_cmd = c1 - c0
    d_ang = a_end - a0
    t0 = during[0]["t_s"]
    t90 = None
    for r in during:
        if d_ang and isinstance(r[fact], float) and abs(r[fact] - a0) >= 0.9 * abs(d_ang):
            t90 = r["t_s"] - t0
            break
    peak = max((abs(r[fact] - a0) for r in during if isinstance(r[fact], float)), default=0.0)
    over = None if not d_ang else (peak - abs(d_ang)) / abs(d_ang) * 100.0
    ripple = max(abs(r[fact] - a_end) for r in tail)
    return dict(
        d_cmd=d_cmd,
        d_ang=d_ang,
        t90=t90,
        over=over,
        ripple=ripple,
        per_us=d_ang / d_cmd,
        dur=during[-1]["t_s"] - t0,
    )


def latency(rows, sw_hi, sw_lo):
    """Щелчок тумблера -> смена управляющего, по самому логу."""
    take, give = [], []
    armed_up = armed_dn = None
    prev = rows[0]
    for r in rows[1:]:
        sw = r["sw"]
        if isinstance(sw, float):
            if sw >= sw_hi and (not isinstance(prev["sw"], float) or prev["sw"] < sw_hi):
                armed_up = r["t_s"]
            if sw <= sw_lo and (not isinstance(prev["sw"], float) or prev["sw"] > sw_lo):
                armed_dn = r["t_s"]
        if r["kto"] == "pi" and prev["kto"] == "pilot" and armed_up is not None:
            take.append((r["t_s"] - armed_up) * 1000)
            armed_up = None
        if r["kto"] == "pilot" and prev["kto"] == "pi" and armed_dn is not None:
            give.append((r["t_s"] - armed_dn) * 1000)
            armed_dn = None
        prev = r
    return take, give


def is_shelf_episode(ep):
    """Определить, относится ли владение Pi к режиму стеллажа (`--do shelf`)."""
    return any(
        isinstance(r.get("faza"), str) and r["faza"].startswith("стеллаж:")
        for r in ep
    )


def shelf_summary(ep):
    """Сводка инвентаризационного прохода `--do shelf` в одном владении Pi."""
    alts = [r["alt"] for r in ep if isinstance(r.get("alt"), float)]
    alt_start = alts[0] if alts else None
    alt_max = max(alts) if alts else None
    alt_end = alts[-1] if alts else None

    pause_count = 0
    pause_dur_s = 0.0
    in_pause = False
    pause_t0 = None
    for i, r in enumerate(ep):
        is_p = r.get("faza") == "стеллаж: пауза (штрихкод)"
        if is_p and not in_pause:
            in_pause = True
            pause_count += 1
            pause_t0 = r["t_s"]
        elif not is_p and in_pause:
            in_pause = False
            if pause_t0 is not None and isinstance(r.get("t_s"), float):
                pause_dur_s += max(0.0, r["t_s"] - pause_t0)
            pause_t0 = None
    if in_pause and pause_t0 is not None and isinstance(ep[-1].get("t_s"), float):
        pause_dur_s += max(0.0, ep[-1]["t_s"] - pause_t0)

    ceiling_hit = any(
        isinstance(r.get("faza"), str) and r["faza"].startswith("стеллаж: потолок") for r in ep
    )
    baro_lost = sum(1 for r in ep if r.get("faza") == "стеллаж: нет барометра (вис)")
    completed = any(
        isinstance(r.get("faza"), str) and r["faza"].startswith("стеллаж: завершён") for r in ep
    )

    rpy_violations = 0
    for r in ep:
        if any(
            not (isinstance(r.get(col), float) and r[col] > 0)
            for col in ("ovr_roll", "ovr_pitch", "ovr_yaw")
        ):
            rpy_violations += 1

    dists = sorted(
        r["dist_front_m"] for r in ep if isinstance(r.get("dist_front_m"), float)
    )
    dist_min = dists[0] if dists else None
    dist_median = dists[len(dists) // 2] if dists else None
    dist_max = dists[-1] if dists else None
    dist_under_1m_rows = sum(1 for d in dists if d < 1.0)
    dist_guard_hits = 0
    dist_guard_rows = 0
    in_guard = False
    for r in ep:
        is_g = isinstance(r.get("faza"), str) and r["faza"].startswith(
            "стеллаж: защита дистанции"
        )
        if is_g:
            dist_guard_rows += 1
            if not in_guard:
                in_guard = True
                dist_guard_hits += 1
        else:
            in_guard = False

    return dict(
        alt_start=alt_start,
        alt_max=alt_max,
        alt_end=alt_end,
        pause_count=pause_count,
        pause_dur_s=pause_dur_s,
        ceiling_hit=ceiling_hit,
        baro_lost=baro_lost,
        completed=completed,
        rpy_violations=rpy_violations,
        rows=len(ep),
        dist_min=dist_min,
        dist_median=dist_median,
        dist_max=dist_max,
        dist_count=len(dists),
        dist_guard_hits=dist_guard_hits,
        dist_guard_rows=dist_guard_rows,
        dist_under_1m_rows=dist_under_1m_rows,
    )


def motors(ep):
    """Баланс выходов моторов и процент времени насыщения микшера."""
    cols = ["out1", "out2", "out3", "out4"]
    vals = [
        [r[c] for c in cols]
        for r in ep
        if all(isinstance(r[c], float) for c in cols)
    ]
    if not vals:
        return None
    lead = [0, 0, 0, 0]
    floor = 0
    for v in vals:
        lead[v.index(max(v))] += 1
        if sorted(v)[2] == min(v):
            floor += 1
    n = len(vals)
    return dict(
        n=n,
        lead=[100.0 * x / n for x in lead],
        floor=100.0 * floor / n,
        lo=[min(v[i] for v in vals) for i in range(4)],
        hi=[max(v[i] for v in vals) for i in range(4)],
    )


def verdict(value, limit, ok_if_less=True):
    if limit is None or value is None:
        return ""
    good = value <= limit if ok_if_less else value >= limit
    return "  [%s порог %g]" % ("OK" if good else "НЕ ПРОШЛО", limit)


def report(rows, a):
    print("строк: %d, длительность %.1f с" % (len(rows), rows[-1]["t_s"]))
    bad_echo = [r for r in rows if r["echo"] == 0]
    if bad_echo:
        print(
            "🔴 подмена не подтверждалась эхом %d строк (первый раз на %.1f с)"
            % (len(bad_echo), bad_echo[0]["t_s"])
        )
    lost = [r for r in rows if r["rc_ok"] == 0]
    if lost:
        print(
            "🔴 полётник не видел пульт %d строк (первый раз на %.1f с)"
            % (len(lost), lost[0]["t_s"])
        )

    take, give = latency(rows, a.sw_hi, a.sw_lo)
    for label, vals in (("взять", take), ("отдать", give)):
        if vals:
            vals = sorted(vals)
            print(
                "щелчок «%s»: %d раз, мин %.0f мс, медиана %.0f мс, макс %.0f мс%s"
                % (
                    label,
                    len(vals),
                    vals[0],
                    vals[len(vals) // 2],
                    vals[-1],
                    verdict(vals[-1], a.latency),
                )
            )

    eps = episodes(rows)
    print("владений Pi: %d" % len(eps))
    for i, ep in enumerate(eps, 1):
        axis = moved_axis(ep)
        dur = ep[-1]["t_s"] - ep[0]["t_s"]
        print(
            "\n--- владение %d: %.1f-%.1f с (%.1f с), режим %s ---"
            % (i, ep[0]["t_s"], ep[-1]["t_s"], dur, ep[0]["rezhim"])
        )
        alt = [r["alt"] for r in ep if isinstance(r["alt"], float)]
        if alt:
            print(
                "высота: %.1f -> %.1f м, размах %.1f м%s"
                % (
                    alt[0],
                    alt[-1],
                    max(alt) - min(alt),
                    verdict(abs(alt[-1] - alt[0]), a.alt),
                )
            )
        if is_shelf_episode(ep):
            sh = shelf_summary(ep)
            print("режим прохода: стеллаж (--do shelf)")
            if sh["alt_start"] is not None:
                print(
                    "  высота стеллажа: старт %.2f м -> макс %.2f м -> конец %.2f м"
                    % (sh["alt_start"], sh["alt_max"], sh["alt_end"])
                )
            else:
                print("  высота стеллажа: нет данных барометра")
            print(
                "  паузы по штрихкоду: %d (суммарно %.1f с)"
                % (sh["pause_count"], sh["pause_dur_s"])
            )
            print(
                "  жёсткий потолок: %s"
                % ("⚠️ СРАБАТЫВАЛ" if sh["ceiling_hit"] else "не срабатывал")
            )
            if sh["baro_lost"]:
                print(
                    "  потеря барометра: %d строк (безопасный вис)" % sh["baro_lost"]
                )
            if sh["dist_count"]:
                print(
                    "  дистанция до стеллажа (TF-Luna): мин %.2f м, медиана %.2f м, макс %.2f м (строк: %d)"
                    % (sh["dist_min"], sh["dist_median"], sh["dist_max"], sh["dist_count"])
                )
                if sh["dist_guard_hits"] or sh["dist_under_1m_rows"]:
                    print(
                        "  защита дистанции (< 1.0 м): ⚠️ срабатываний %d "
                        "(строк в защите: %d, строк < 1.0 м: %d)"
                        % (
                            sh["dist_guard_hits"],
                            sh["dist_guard_rows"],
                            sh["dist_under_1m_rows"],
                        )
                    )
                else:
                    print("  защита дистанции (< 1.0 м): не срабатывала")
            if sh["rpy_violations"] == 0:
                print(
                    "  полный перехват RPY (стики пилота отключены): OK (%d/%d строк Pi)"
                    % (sh["rows"], sh["rows"])
                )
            else:
                print(
                    "  🔴 НАРУШЕН полный перехват RPY (проброс 0 на стики пилота): "
                    "%d из %d строк Pi" % (sh["rpy_violations"], sh["rows"])
                )
        elif axis is None:
            print(
                "команда не менялась (нулевой тест): расходимости смотреть "
                "по размаху высоты и угла"
            )
        else:
            cmd, fact, label = axis
            print("ось: %s" % label)
            ph = phases(ep)
            steps = []
            for j, (name, rowset) in enumerate(ph):
                before = ph[j - 1][1] if j else None
                mt = step(before, rowset, cmd, fact)
                if mt is None:
                    continue
                steps.append(mt)
                print(
                    "  фаза «%s»: команда %+.0f мкс -> отклик %+.1f (%.4f ед/мкс)"
                    % (name, mt["d_cmd"], mt["d_ang"], mt["per_us"])
                )
                print(
                    "    время выхода 90%%: %s%s"
                    % (
                        "%.2f с" % mt["t90"] if mt["t90"] else "не достигнут",
                        verdict(mt["t90"], a.t90),
                    )
                )
                print(
                    "    перерегулирование: %s%s"
                    % (
                        "%.0f%%" % mt["over"] if mt["over"] is not None else "—",
                        verdict(mt["over"], a.overshoot),
                    )
                )
                print(
                    "    установившаяся дрожь: %.2f%s"
                    % (mt["ripple"], verdict(mt["ripple"], a.ripple))
                )
            plus = [s for s in steps if s["d_cmd"] > 0]
            minus = [s for s in steps if s["d_cmd"] < 0]
            if plus and minus:
                p = sum(abs(s["per_us"]) for s in plus) / len(plus)
                m = sum(abs(s["per_us"]) for s in minus) / len(minus)
                asym = abs(p - m) / max(p, m) * 100.0
                print(
                    "  симметрия +/-: %.4f против %.4f ед/мкс, расхождение %.0f%%%s"
                    % (p, m, asym, verdict(asym, a.asym))
                )
            if steps:
                sign = "+" if steps[0]["per_us"] > 0 else "-"
                print(
                    "  ЗНАК: стик + даёт %s по «%s» (%.4f ед/мкс) — это измерение"
                    % (sign, label, steps[0]["per_us"])
                )
        mt = motors(ep)
        if mt:
            print(
                "выходы: лидировали %s%% времени, три на общем минимуме %.0f%% времени"
                % ("/".join("%.0f" % x for x in mt["lead"]), mt["floor"])
            )
            print(
                "  диапазоны: %s"
                % ", ".join(
                    "out%d %.0f..%.0f" % (k + 1, mt["lo"][k], mt["hi"][k])
                    for k in range(4)
                )
            )
            top = max(range(4), key=lambda k: mt["lead"][k])
            if mt["lead"][top] > 80 and mt["floor"] > 50:
                print(
                    "  🔴 один выход вытянут почти всё время при трёх на минимуме (выход %d)"
                    % (top + 1)
                )

    if not any((a.t90, a.overshoot, a.ripple, a.asym, a.alt, a.latency)):
        print("\n⚠️ Пороги приёмки не заданы — вердикта нет, только числа.")
        print("   Назначить ключами (--t90, --overshoot, --ripple, --asym, --alt, --latency).")


def main(a):
    for path in a.log:
        print("=" * 70)
        print(path)
        report(read(path), a)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    p = argparse.ArgumentParser()
    p.add_argument("log", nargs="+", help="CSV из fpv_handoff.py")
    p.add_argument("--sw-hi", type=float, default=1700)
    p.add_argument("--sw-lo", type=float, default=1600)
    p.add_argument("--t90", type=float, help="порог: время выхода 90%%, с")
    p.add_argument("--overshoot", type=float, help="порог: перерегулирование, %%")
    p.add_argument("--ripple", type=float, help="порог: дрожь на установившемся")
    p.add_argument("--asym", type=float, help="порог: расхождение +/-, %%")
    p.add_argument("--alt", type=float, help="порог: уход высоты за владение, м")
    p.add_argument("--latency", type=float, help="порог: задержка щелчка, мс")
    main(p.parse_args())
