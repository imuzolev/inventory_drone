#!/usr/bin/env python3
"""Главный цикл fpv_handoff.main() целиком: что реально уходит в линк.

Зачем отдельный файл. `test_fpv_handoff.py` проверяет РЕШЕНИЯ класса
Supervisor, а баг ERR-S-002 прячется в зазоре между решением и тем, что ушло
на провод. Здесь проверяется именно провод: последовательность кадров
RC_CHANNELS_OVERRIDE, их темп, момент появления относительно щелчка тумблера
и содержимое CSV.

Фейковый полётник моделирует измеренную семантику ArduPilot:
  * под подменой RC_CHANNELS отдаёт НАШИ значения в активных (ненулевых)
    каналах 1-4 и значения пульта в остальных и в 5-8 — у подмены есть эхо;
  * подмена протухает сама через RC_OVERRIDE_TIME, если её перестать слать;
  * при выключенном пульте RC_CHANNELS идут с ПРЕЖНИМ темпом и залипшими
    значениями, а гаснет health-бит RC_RECEIVER в SYS_STATUS;
  * бит 1 (значение 2) в RC_OPTIONS отключает подмену молча.

Запуск: py -3 -m pytest real/flight/tests/test_fpv_loop.py -q
"""

import argparse
import io
import math
import os
import shutil
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ardupilot"))

import fc as fc_mod  # noqa: E402
import fpv_handoff  # noqa: E402

# Режимы ArduCopter (НЕ путать с ArduPlane!).
MODE_STABILIZE = 0
MODE_ALT_HOLD = 2
MODE_LOITER = 5
RC_RECEIVER_BIT = 1 << 16
PILOT = (1500, 1500, 1450, 1500)  # крен, тангаж, газ, рыскание у пилота
SW_CH = 7

_passed = 0
_failed = 0


def check(name, condition, detail=""):
    global _passed, _failed
    if condition:
        _passed += 1
    else:
        _failed += 1
        print("  FAIL: %s%s" % (name, " — %s" % detail if detail else ""))


class Clock:
    """Часы, которые двигает не процессор, а расписание фейкового полётника."""

    def __init__(self):
        self.t = 1000.0

    def time(self):
        return self.t

    def sleep(self, sec):
        self.t += sec


class Msg:
    def __init__(self, kind, **kw):
        self._kind = kind
        self.__dict__.update(kw)

    def get_type(self):
        return self._kind


class ScriptedFC:
    """Полётник со скриптованным потоком сообщений и измеренной семантикой."""

    target_system = 1
    target_component = 1

    RATES = {
        "RC_CHANNELS": 0.02,
        "ATTITUDE": 0.05,
        "SYS_STATUS": 0.2,
        "HEARTBEAT": 0.25,
        "SCALED_PRESSURE": 0.1,
        "SERVO_OUTPUT_RAW": 0.1,
    }

    def __init__(self, clock, params, script=(), override_time=3.0):
        self.clock = clock
        self.params = dict(params)
        self.script = sorted(script)  # (время от старта, ключ, значение)
        self.t0 = clock.t
        self.override_time = override_time
        self.mav = FakeMav(self)
        self.sw = 1000
        self.mode = MODE_ALT_HOLD
        self.rc_health = True
        self.ignore_overrides = False
        self.tilt = 0.0
        self.press = 1013.25  # гПа, барометр
        self.ovr = None  # (время, (кан1..4))
        self.next = dict((k, clock.t) for k in self.RATES)
        self.param_asked = None

    def _apply_script(self):
        while self.script and self.clock.t - self.t0 >= self.script[0][0]:
            _, key, val = self.script.pop(0)
            setattr(self, key, val)

    def _channels(self):
        ch = list(PILOT) + [1500, 1500, self.sw, 1000]
        # Подмена живёт RC_OVERRIDE_TIME и перебивает ненулевые каналы 1-4.
        if self.ovr and not self.ignore_overrides:
            t_ovr, vals = self.ovr
            if self.clock.t - t_ovr <= self.override_time:
                for i, v in enumerate(vals):
                    if v != 0:
                        ch[i] = v
        return ch

    def _make(self, kind):
        if kind == "RC_CHANNELS":
            ch = self._channels()
            kw = dict(("chan%d_raw" % (i + 1), v) for i, v in enumerate(ch))
            for i in range(len(ch), 18):
                kw["chan%d_raw" % (i + 1)] = 0
            kw["chancount"] = 8
            return Msg("RC_CHANNELS", **kw)
        if kind == "ATTITUDE":
            return Msg(
                "ATTITUDE",
                roll=math.radians(self.tilt),
                pitch=0.0,
                yaw=0.0,
                rollspeed=0.0,
                pitchspeed=0.0,
                yawspeed=0.0,
            )
        if kind == "SYS_STATUS":
            health = RC_RECEIVER_BIT if self.rc_health else 0
            return Msg(
                "SYS_STATUS",
                voltage_battery=24000,
                onboard_control_sensors_present=RC_RECEIVER_BIT,
                onboard_control_sensors_health=health,
            )
        if kind == "HEARTBEAT":
            return Msg("HEARTBEAT", custom_mode=self.mode, base_mode=0)
        if kind == "SCALED_PRESSURE":
            return Msg("SCALED_PRESSURE", press_abs=self.press)
        return Msg(
            "SERVO_OUTPUT_RAW",
            servo1_raw=1500,
            servo2_raw=1500,
            servo3_raw=1500,
            servo4_raw=1500,
        )

    def recv_match(self, type=None, blocking=False, timeout=None):
        kinds = [type] if isinstance(type, str) else list(type or [])
        if "PARAM_VALUE" in kinds:
            name = self.param_asked
            if name in self.params:
                return Msg("PARAM_VALUE", param_id=name, param_value=self.params[name])
            return None
        wanted = [k for k in kinds if k in self.RATES] or list(self.RATES)
        kind = min(wanted, key=lambda k: self.next[k])
        self.clock.t = max(self.clock.t, self.next[kind])
        self.next[kind] += self.RATES[kind]
        self._apply_script()
        return self._make(kind)


class FakeMav:
    def __init__(self, fc):
        self.fc = fc
        self.wire = []  # (время, кадр из 8 каналов) — то, что на проводе
        self.commands = []

    def rc_channels_override_send(self, sysid, compid, *chans):
        self.wire.append((self.fc.clock.t, tuple(chans)))
        if any(chans[:4]):
            self.fc.ovr = (self.fc.clock.t, chans[:4])
        else:
            self.fc.ovr = None  # нули = отпустить немедленно
        self.fc.clock.t += 0.0005  # кадр не бесплатен

    def param_request_read_send(self, sysid, compid, name, index):
        self.fc.param_asked = name.decode() if isinstance(name, bytes) else name

    def command_long_send(self, *a, **kw):
        self.commands.append(a)

    def play_tune_send(self, *a, **kw):
        self.commands.append(("PLAY_TUNE",) + a)


PARAMS = {
    "RC_OVERRIDE_TIME": 3.0,
    "FLTMODE_CH": 8.0,
    "RC7_OPTION": 0.0,
    "RC_OPTIONS": 32.0,
    "ATC_ANGLE_MAX": 30.0,
    "RCMAP_ROLL": 1.0,
    "RCMAP_PITCH": 2.0,
    "RCMAP_THROTTLE": 3.0,
    "RCMAP_YAW": 4.0,
    "RC3_MIN": 1000.0,
    "RC3_MAX": 2000.0,
}


def args(**kw):
    d = dict(
        scan=False,
        scan_channels=8,
        sw_ch=SW_CH,
        sw_hi=1700,
        sw_lo=1600,
        do="level",
        axis="pitch",
        sine_hz=0.5,
        cycles=3,
        deflect=60,
        deflect_thr=0,
        settle=3.0,
        hold=2.0,
        hover_thr=0,
        max_sec=0.0,
        max_angle=0.0,
        max_rate=400.0,
        min_volt=21.0,
        rc_timeout=0.5,
        tel_timeout=1.0,
        hz=20.0,
        release_hz=5.0,
        max_override_time=3.0,
        allow_no_timeout=False,
        rc_probe=0.5,
        start_timeout=5.0,
        run_sec=20.0,
        echo_window=1.0,
        tune=False,
        grace=5.0,
        release_burst=1.0,
        take_mode="alt_hold",
        go_ch=0,
        go_hi=1700,
        go_lo=1600,
        go_wait=0.0,
        log=None,
    )
    d.update(kw)
    return argparse.Namespace(**d)


def run_loop(script, tmp, quiet=True, syncs=None, **kw):
    """Прогнать main() на фейковом линке. Возвращает (fc, wire, rows, out)."""
    clock = Clock()
    fc = ScriptedFC(clock, PARAMS, script)
    a = args(log=os.path.join(tmp, "fpv_test.csv"), **kw)
    real_time, real_connect = fpv_handoff.time, fpv_handoff.connect
    real_fsync = fpv_handoff.os.fsync

    def counted_fsync(fd):
        syncs.append(fd)
        return real_fsync(fd)

    fpv_handoff.time = clock
    fpv_handoff.connect = lambda: fc
    if syncs is not None:
        fpv_handoff.os.fsync = counted_fsync
    out = io.StringIO()
    stdout, sys.stdout = sys.stdout, out
    try:
        fpv_handoff.main(a)
    finally:
        sys.stdout = stdout
        fpv_handoff.time, fpv_handoff.connect = real_time, real_connect
        fpv_handoff.os.fsync = real_fsync
    with open(a.log, encoding="utf-8") as f:
        rows = [r.split(",") for r in f.read().strip().split("\n")]
    if not quiet:
        print(out.getvalue())
    return fc, fc.mav.wire, rows, out.getvalue()


def is_release(frame):
    return all(v == 0 for v in frame)


def run():
    global _passed, _failed
    _passed = 0
    _failed = 0
    tmp = tempfile.mkdtemp(prefix="fpv_loop_")
    try:
        _run(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def _run(tmp):
    # --- 1. Пилот рулит: на проводе только «отпустить» ------------------------
    syncs = []
    fc, wire, rows, out = run_loop([], tmp, run_sec=5.0, syncs=syncs)
    check(
        "основной CSV закрепляется на носителе во время работы, не только при выходе",
        len(syncs) >= 3,
        "fsync: %d" % len(syncs),
    )
    check(
        "пока рулит пилот, в линк уходят ТОЛЬКО нули",
        wire and all(is_release(f) for _, f in wire),
        str([f for _, f in wire if not is_release(f)][:3]),
    )
    start = wire[0][0]
    burst = [t for t, _ in wire if t <= start + 1.5]
    quiet = [t for t, _ in wire if start + 2.0 < t < start + 4.0]
    check(
        "кадры «отпустить» на старте идут, а не молчат",
        len(burst) >= 3,
        "кадров %d" % len(burst),
    )
    check(
        "темп внутри пачки около --release-hz 5 Гц",
        3.0 <= (len(burst) - 1) / max(burst[-1] - start, 1e-6) <= 12.0,
        "%.1f Гц" % ((len(burst) - 1) / max(burst[-1] - start, 1e-6)),
    )
    check(
        "после пачки скрипт молчит — полётник снова видит пульт",
        not quiet,
        "ещё %d кадров" % len(quiet),
    )

    # --- 2. Щелчок вверх: подмена появляется в том же обороте цикла -----------
    fc, wire, rows, out = run_loop([(2.0, "sw", 1900)], tmp, run_sec=6.0)
    take = [(t, f) for t, f in wire if not is_release(f)]
    check("после щелчка вверх подмена уходит в линк", bool(take), out[-400:])
    if take:
        t_click = 1000.0 + 2.0
        lag = take[0][0] - t_click
        check(
            "подмена уходит не позже одного кадра RC_CHANNELS после щелчка",
            0 <= lag <= 0.025,
            "задержка %.1f мс" % (lag * 1000),
        )
        first = take[0][1]
        check(
            "первый же кадр подмены — со стиками пилота, без рывка",
            first[0] == PILOT[0] and first[1] == PILOT[1],
            str(first),
        )
        check(
            "в ALT_HOLD газ = середина RC3_MIN..MAX, а не стик пилота",
            first[2] == 1500,
            str(first),
        )
        check(
            "каналы 5-8 отпущены в КАЖДОМ кадре подмены",
            all(f[4:] == (0, 0, 0, 0) for _, f in take),
            str(take[0][1]),
        )

    # --- 3. Темп подмены ограничен, а не «сколько успеет цикл» ---------------
    hold = [t for t, f in wire if not is_release(f)]
    if len(hold) > 5:
        rate = (len(hold) - 1) / (hold[-1] - hold[0])
        check(
            "темп подмены держится около --hz 20",
            15.0 <= rate <= 25.0,
            "%.1f Гц" % rate,
        )

    # --- 4. Щелчок вниз: release уходит ДО следующего кадра подмены ----------
    fc, wire, rows, out = run_loop(
        [(2.0, "sw", 1900), (5.0, "sw", 1000)], tmp, run_sec=8.0
    )
    t_back = 1000.0 + 5.0
    after = [(t, f) for t, f in wire if t >= t_back]
    check(
        "после щелчка вниз первый же кадр на проводе — нули",
        bool(after) and is_release(after[0][1]),
        str(after[:2]),
    )
    if after:
        lag = after[0][0] - t_back
        check(
            "возврат уходит не позже одного кадра RC_CHANNELS",
            0 <= lag <= 0.025,
            "задержка %.1f мс" % (lag * 1000),
        )
    check(
        "после возврата подмены на проводе больше нет",
        all(is_release(f) for t, f in wire if t >= t_back),
        "есть подмена",
    )

    # --- 5. Пять переключений подряд: каждое видно на проводе ----------------
    script = []
    for i in range(5):
        script += [(2.0 + i * 2.0, "sw", 1900), (3.0 + i * 2.0, "sw", 1000)]
    fc, wire, rows, out = run_loop(script, tmp, run_sec=14.0)
    blocks = 0
    prev = True
    for _, f in wire:
        cur = is_release(f)
        if prev and not cur:
            blocks += 1
        prev = cur
    check(
        "пять щелчков туда-обратно — пять блоков подмены на проводе",
        blocks == 5,
        "блоков %d" % blocks,
    )

    # --- 6. Смена режима под Pi: release на проводе ---------------------------
    fc, wire, rows, out = run_loop(
        [(2.0, "sw", 1900), (5.0, "mode", MODE_STABILIZE)], tmp, run_sec=9.0
    )
    t_mode = 1000.0 + 5.0
    check(
        "смена режима под Pi -> подмена с провода исчезает",
        all(is_release(f) for t, f in wire if t >= t_mode + 0.3),
        "подмена продолжается",
    )
    check("смена режима названа в консоли", "режим сменён" in out, out[-300:])
    check(
        "и тумблер вверху НЕ возвращает управление сам",
        "ПРИНЯТО" not in out.split("режим сменён")[1],
        out[-300:],
    )

    # --- 7. Пульт пропал: ловится health-битом, а не молчанием RC_CHANNELS ----
    fc, wire, rows, out = run_loop(
        [(2.0, "sw", 1900), (5.0, "rc_health", False)], tmp, run_sec=9.0
    )
    t_fail = 1000.0 + 5.0
    check(
        "потеря пульта -> подмена снята с провода",
        all(is_release(f) for t, f in wire if t >= t_fail + 0.5),
        "подмена продолжается вслепую",
    )
    check("потеря пульта названа в консоли", "потерял пульт" in out, out[-400:])
    frames_after = [t for t, f in wire if t >= t_fail]
    check(
        "кадры RC_CHANNELS при этом НЕ прекращались (иначе тест бессмыслен)",
        len(frames_after) > 3,
        "кадров %d" % len(frames_after),
    )

    # --- 8. Подмена не действует (бит RC_OPTIONS поднят на лету) -------------
    fc, wire, rows, out = run_loop(
        [(2.0, "sw", 1900), (5.0, "ignore_overrides", True)],
        tmp,
        do="pitch",
        settle=0.5,
        hold=2.0,
        run_sec=12.0,
    )
    check(
        "подмена без эха -> управление возвращается пилоту",
        "не подтверждается эхом" in out,
        out[-500:],
    )
    t_ign = 1000.0 + 5.0
    stopped = [t for t, f in wire if t > t_ign and not is_release(f)]
    check(
        "и подмена перестаёт уходить в линк вскоре после отказа эха",
        not stopped or max(stopped) - t_ign < 2.5,
        "слали ещё %.1f с" % ((max(stopped) - t_ign) if stopped else 0),
    )

    # --- 8b. Дедлайн владения ------------------------------------------------
    fc, wire, rows, out = run_loop(
        [(1.0, "sw", 1900)], tmp, max_sec=4.0, run_sec=10.0
    )
    check("дедлайн владения назван в консоли", "выдержка" in out, out[-300:])
    last = max([t for t, f in wire if not is_release(f)] or [0])
    check(
        "по дедлайну подмена уходит с провода сама",
        last and last - (1000.0 + 1.0) <= 4.5,
        "подмена длилась %.1f с при пределе 4" % (last - 1001.0),
    )
    check(
        "и обратно сам не берёт, пока тумблер вверху",
        "ПРИНЯТО" not in out.split("выдержка")[1],
        out[-300:],
    )

    fc, wire, rows, out = run_loop(
        [], tmp, do="pitch", settle=1.0, hold=2.0, max_sec=-1.0, run_sec=3.0
    )
    check(
        "умолчание предела считается от длины упражнения, а не круглым числом",
        "предел владения: 12 с (ожидание 0 + упражнение 7)" in out,
        out[:600],
    )

    # --- 8c. Передача сразу в нулевой тест, без движения-квитанции ------------
    fc, wire, rows, out = run_loop([(1.0, "sw", 1900)], tmp, do="level", run_sec=5.0)
    ovr = [f for _, f in wire if not is_release(f)]
    check(
        "все кадры нулевого теста остаются на стиках пилота",
        ovr and all(f[:2] == PILOT[:2] for f in ovr),
        str(ovr[:3]),
    )
    idx = dict((n, i) for i, n in enumerate(rows[0]))
    fazy = {r[idx["faza"]] for r in rows[1:] if r[idx["faza"]]}
    check("в журнале нет фаз движения-квитанции", fazy == {"ровно"}, str(fazy))

    # --- 8d. Единицы ANGLE_MAX -----------------------------------------------
    class _A:
        max_angle = 0.0

    for raw, want, label in (
        (3000.0, 30.0, "сантиградусы 3000"),
        (30.0, 30.0, "градусы 30"),
        (4500.0, 45.0, "сантиградусы 4500"),
    ):
        clock = Clock()
        fc4 = ScriptedFC(clock, dict(PARAMS, ATC_ANGLE_MAX=raw), [])
        out4 = io.StringIO()
        stdout, sys.stdout = sys.stdout, out4
        try:
            got = fpv_handoff.angle_limit(fc4, _A())
        finally:
            sys.stdout = stdout
        check(
            "ANGLE_MAX %s -> порог %.0f°" % (label, want),
            got == want,
            "получено %s" % got,
        )

    clock = Clock()
    fc5 = ScriptedFC(clock, dict(PARAMS, ATC_ANGLE_MAX=0.4), [])
    out5 = io.StringIO()
    stdout, sys.stdout = sys.stdout, out5
    code = None
    try:
        fpv_handoff.angle_limit(fc5, _A())
    except SystemExit as e:
        code = e.code
    finally:
        sys.stdout = stdout

    real_get_param = fpv_handoff.get_param
    fpv_handoff.get_param = lambda m, name, timeout=0.05: fc_mod.get_param(
        m, name, timeout=timeout
    )
    try:
        clock = Clock()
        old = dict(PARAMS)
        old.pop("ATC_ANGLE_MAX", None)
        fc6 = ScriptedFC(clock, dict(old, ANGLE_MAX=3000.0), [])
        out6 = io.StringIO()
        stdout, sys.stdout = sys.stdout, out6
        try:
            got_old = fpv_handoff.angle_limit(fc6, _A())
        finally:
            sys.stdout = stdout
    finally:
        fpv_handoff.get_param = real_get_param
    check(
        "старое имя ANGLE_MAX (4.5.6) тоже понимается",
        got_old == 30.0,
        "получено %s" % got_old,
    )

    check("бессмысленный предел наклона останавливает старт", code == 4, "код %s" % code)
    check(
        "и просит задать порог руками",
        "--max-angle" in out5.getvalue(),
        out5.getvalue()[-200:],
    )

    # --- 9. Упражнение: что уходит на провод в фазах -------------------------
    fc, wire, rows, out = run_loop(
        [(1.0, "sw", 1900)],
        tmp,
        do="pitch",
        settle=1.0,
        hold=1.0,
        deflect=60,
        run_sec=8.0,
    )
    pitch = set(f[1] for _, f in wire if not is_release(f))
    check(
        "ступенька по тангажу уходит и в плюс, и в минус",
        {PILOT[1] + 60, PILOT[1] - 60} <= pitch,
        str(sorted(pitch)),
    )
    check(
        "крен в упражнении по тангажу не трогается",
        set(f[0] for _, f in wire if not is_release(f)) == {PILOT[0]},
        str(set(f[0] for _, f in wire if not is_release(f))),
    )

    # --- 10. Синусоида: непрерывная форма реально доезжает до провода --------
    fc, wire, rows, out = run_loop(
        [(1.0, "sw", 1900)],
        tmp,
        do="sine",
        settle=1.0,
        sine_hz=0.5,
        cycles=2,
        deflect=100,
        run_sec=10.0,
    )
    vals = [f[1] for _, f in wire if not is_release(f)]
    check(
        "синусоида даёт много разных значений, а не две ступеньки",
        len(set(vals)) > 10,
        "значений %d" % len(set(vals)),
    )
    check(
        "синусоида не выходит за --deflect",
        vals and max(abs(v - PILOT[1]) for v in vals) <= 100,
        "максимум %d" % (max(abs(v - PILOT[1]) for v in vals) if vals else 0),
    )
    check("в линк уходят целые мкс", all(isinstance(v, int) for v in vals))

    # --- 11. climb только в ALT_HOLD -----------------------------------------
    fc, wire, rows, out = run_loop(
        [(1.0, "sw", 1900)],
        tmp,
        do="climb",
        settle=1.0,
        hold=1.0,
        deflect_thr=80,
        run_sec=8.0,
    )
    thr = set(f[2] for _, f in wire if not is_release(f))
    check(
        "climb двигает газ вверх и вниз от висения",
        max(thr) > 1500 and min(thr) < 1500,
        str(sorted(thr)),
    )
    check(
        "снижение слабее набора (собственная струя портит баро)",
        max(thr) - 1500 > 1500 - min(thr),
        str(sorted(thr)),
    )

    fc2 = ScriptedFC(Clock(), PARAMS, [])
    fc2.mode = MODE_STABILIZE
    clock = fc2.clock
    a = args(
        log=os.path.join(tmp, "fpv_qstab.csv"),
        do="climb",
        run_sec=6.0,
        take_mode="any",
    )
    real_time, real_connect = fpv_handoff.time, fpv_handoff.connect
    fpv_handoff.time, fpv_handoff.connect = clock, lambda: fc2
    fc2.script = [(1.0, "sw", 1900)]
    out2 = io.StringIO()
    stdout, sys.stdout = sys.stdout, out2
    try:
        fpv_handoff.main(a)
    finally:
        sys.stdout = stdout
        fpv_handoff.time, fpv_handoff.connect = real_time, real_connect
    check(
        "climb в STABILIZE не берётся: там стик газа — тяга",
        "climb только в ALT_HOLD" in out2.getvalue(),
        out2.getvalue()[-300:],
    )
    check(
        "и на провод в STABILIZE ушли только нули",
        all(is_release(f) for _, f in fc2.mav.wire),
    )

    # --- 12. Лог: то же самое, но в CSV --------------------------------------
    fc, wire, rows, out = run_loop(
        [(3.0, "press", 1013.25 - 1.2)], tmp, run_sec=6.0
    )
    alts = [r[rows[0].index("alt")] for r in rows[1:]]
    check("до первого ответа барометра высота пустая, а не 0", alts[0] == "", str(alts[:3]))
    check("на старте высота 0 — отсчёт от земли", "0.00" in alts[:20], str(alts[:20]))
    check(
        "давление упало на 1.2 гПа — высота ~+10 м",
        9.0 < float(alts[-1]) < 11.0,
        str(alts[-3:]),
    )

    fc, wire, rows, out = run_loop(
        [(2.0, "sw", 1900), (5.0, "sw", 1000)],
        tmp,
        do="pitch",
        settle=0.5,
        hold=1.0,
        run_sec=8.0,
    )
    head = rows[0]
    check("в CSV есть колонка эха подмены", "echo" in head, str(head))
    check("в CSV есть признак живого пульта", "rc_ok" in head, str(head))
    check("в CSV есть абсолютное время", "t_unix" in head, str(head))
    idx = dict((n, i) for i, n in enumerate(head))
    body = rows[1:]
    check(
        "в CSV одинаковое число колонок во всех строках",
        all(len(r) == len(head) for r in body),
        str([len(r) for r in body[:5]]),
    )
    kto = [r[idx["kto"]] for r in body]
    check("в CSV записаны оба владельца", "pi" in kto and "pilot" in kto)
    pi_rows = [r for r in body if r[idx["kto"]] == "pi"]
    check(
        "под Pi в CSV записана команда, ушедшая в линк",
        all(r[idx["ovr_pitch"]] not in ("", None) for r in pi_rows),
    )
    check(
        "эхо подмены подтверждено в логе",
        any(r[idx["echo"]] == "1" for r in pi_rows),
        str(set(r[idx["echo"]] for r in pi_rows)),
    )
    check(
        "признак пульта в логе стоит «жив»",
        all(r[idx["rc_ok"]] in ("1", "") for r in body),
    )
    check(
        "фазы упражнения попали в лог",
        len(set(r[idx["faza"]] for r in pi_rows)) >= 2,
        str(set(r[idx["faza"]] for r in pi_rows)),
    )

    # --- 13. Скрипт нигде не взводит и не разоружает --------------------------
    arm_cmd = fc_mod.MAV_CMD_COMPONENT_ARM_DISARM
    check(
        "за весь прогон не отправлено ни одной команды arm/disarm",
        all(len(c) < 4 or c[3] != arm_cmd for c in fc.mav.commands),
        str([c for c in fc.mav.commands if len(c) > 3 and c[3] == arm_cmd]),
    )

    # --- 14. Стартовые отказы главного цикла ---------------------------------
    for name, params, needle in (
        (
            "подмена запрещена битом RC_OPTIONS",
            dict(PARAMS, RC_OPTIONS=34.0),
            "ИГНОРИРУЕТ подмену",
        ),
        (
            "порог наклона ниже бортового предела",
            PARAMS,
            "МЕНЬШЕ ATC_ANGLE_MAX",
        ),
    ):
        clock = Clock()
        fc3 = ScriptedFC(clock, params, [])
        a = args(
            log=os.path.join(tmp, "fpv_pf.csv"),
            max_angle=20.0 if "наклон" in name else 0.0,
        )
        real_time, real_connect = fpv_handoff.time, fpv_handoff.connect
        fpv_handoff.time, fpv_handoff.connect = clock, lambda: fc3
        out3 = io.StringIO()
        stdout, sys.stdout = sys.stdout, out3
        code = None
        try:
            fpv_handoff.main(a)
        except SystemExit as e:
            code = e.code
        finally:
            sys.stdout = stdout
            fpv_handoff.time, fpv_handoff.connect = real_time, real_connect
        check("старт отменён: %s" % name, code == 4, "код %s" % code)
        check(
            "и сказано почему: %s" % name,
            needle in out3.getvalue(),
            out3.getvalue()[-300:],
        )
        check(
            "и в линк не ушло ни кадра: %s" % name,
            not fc3.mav.wire,
            str(fc3.mav.wire[:2]),
        )

    print(
        "test_fpv_loop: %s (%d проверок)"
        % ("PASS" if not _failed else "FAIL", _passed + _failed)
    )
    assert not _failed, "%d проверок провалено" % _failed


def test_run():
    """Точка входа для pytest: проверки живут в run() на голых assert."""
    run()


if __name__ == "__main__":
    run()
