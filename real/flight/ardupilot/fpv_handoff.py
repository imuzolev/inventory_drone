#!/usr/bin/env python3
"""Пульт <-> Orange Pi 5B: тумблер меняет управляющего сколько угодно раз подряд.

    python3 fpv_handoff.py --scan                # найти каналы тумблеров (ничего не шлёт)
    python3 fpv_handoff.py                       # Pi держит ровно (нулевой тест)
    python3 fpv_handoff.py --do pitch            # симметричная ступенька по тангажу
    python3 fpv_handoff.py --do climb            # газовая ступенька (только ALT_HOLD)
    python3 fpv_handoff.py --do shelf            # автономный вертикальный проход вдоль стеллажа (ALT_HOLD, все 4 канала)
    python3 fpv_handoff.py --do motors --go-ch 0 --take-mode any --hold 3 --deflect 80  # ⚠️ СТЕНД, ВИНТЫ СНЯТЫ

Перенесено из эталона Коптера `interceptor_sling` (`v1.0-copter-gold`) и адаптировано
под задачи инвентаризации склада в `inventory_drone` (удалена перехватческая NPU/шариковая
логика, добавлено автономное упражнение `--do shelf` с полным 4-канальным перехватом).

Управление тумблером (по умолчанию `--go-ch 0`, CH8 не используется)
--------------------------------------------------------------------
    ch6 (--sw-ch)  КТО РУЛИТ И СТАРТ УПРАЖНЕНИЯ.
                   Вверх — управление у Pi, упражнение начинается сразу.
                   Вниз  — мгновенный возврат всех каналов пилоту.

    Опционально можно включить второй тумблер (--go-ch N): тогда по ch6 вверх
    Pi держит ровно и ждёт chN вверх для старта упражнения.

⚠️ Позиции у нас нет ни от GPS, ни от оптического потока (пока не установлен
MTF-01 / Mid-360): Pi держит УГЛЫ И ВЫСОТУ, а не точку. Висение при сквозняке
уносит аппарат от исходного места.

Взлетает и садится оператор с пульта. ARM/DISARM выполняются только по явному
запросу оператора; автоматического взвода при запуске, по тумблеру или по
таймеру нет. Пульт имеет приоритет, а тумблер аварийного стопа моторов (CH5)
остаётся независимой аппаратной защитой.

Режим сканирования стеллажа (`--do shelf`, Э3–Э4)
-------------------------------------------------
* Работает ТОЛЬКО в `ALT_HOLD` (где стик газа `ch3` задаёт вертикальную скорость:
  `1500` — вис, выше `1500 + THR_DZ` — плавный подъём, ниже `1500 - THR_DZ` — спуск).
* Полный 4-канальный перехват `(1500, 1500, thr_pwm, 1500)` в `RC_CHANNELS_OVERRIDE`:
  под управлением Pi стики пилота по всем 4 осям (`roll`, `pitch`, `thr`, `yaw`)
  полностью игнорируются — борт работает автономно. Возврат пилоту — `CH6` вниз,
  мгновенная остановка моторов — `CH5` вниз.
* Подъём по барометру от исходной высоты `alt0` до `alt0 + --shelf-top`,
  короткая выдержка наверху и плавный спуск к `alt0`.
* Пауза по маркеру читалки штрихкодов (`/dev/shm/inventory-barcode-pause`)
  с проверкой свежести (`--shelf-pause-ttl`) и ограничением длительности
  (`--shelf-pause-max`).
* Жёсткий потолок `alt0 + --shelf-top + --shelf-ceiling-margin`: при достижении
  подъём немедленно прекращается и начинается спуск.
* При потере барометра (`alt is None`) аппарат переходит в безопасный вис
  (`hover_thr`) до восстановления данных или возврата управления пилоту.

Запуск на Orange Pi 5B (обязательно через systemd или screen):

    DRONE_FC=/dev/ttyS0 python3 fpv_handoff.py --do shelf
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fc import (  # noqa: E402
    MAV_CMD_COMPONENT_ARM_DISARM,
    MODE_ACRO,
    MODE_ALT_HOLD,
    MODE_BRAKE,
    MODE_GUIDED,
    MODE_GUIDED_NOGPS,
    MODE_LAND,
    MODE_LOITER,
    MODE_POSHOLD,
    MODE_RTL,
    MODE_STABILIZE,
    MODE_THROW,
    RC_TRIM,
    arm,
    connect,
    fc_address,
    get_param,
    next_log,
    rc_override,
    rc_release,
    request_stream,
    set_mode,
)

HEARTBEAT = 0
SYS_STATUS = 1
SCALED_PRESSURE = 29
ATTITUDE = 30
LOCAL_POSITION_NED = 32
SERVO_OUTPUT_RAW = 36
RC_CHANNELS = 65
DISTANCE_SENSOR = 132

# Ориентация дальномеров (TF-Luna вперёд/боковые, MTF-01 вниз) в MAV_SENSOR_ORIENTATION.
DIST_ORIENT_FORWARD = 0
DIST_ORIENT_RIGHT = 2
DIST_ORIENT_LEFT = 6
DIST_ORIENT_DOWN = 25
DIST_GUARD_HYST_M = 0.12

# MAV_SYS_STATUS_SENSOR_RC_RECEIVER в SYS_STATUS: полётник сам сообщает, видит
# он пульт или нет.
RC_RECEIVER_BIT = 1 << 16

INF = float("inf")

# Команда «снять подмену немедленно».
RELEASE = "release"

# Фаза инвентаризационного прохода вдоль стеллажа.
SHELF = "стеллаж"

# Белый список режимов ArduCopter.
PI_MODES = (MODE_STABILIZE, MODE_ALT_HOLD, MODE_LAND)

# Бит RC_OPTIONS, запрещающий MAVLink-подмену (значение 2).
RC_OPT_IGNORE_OVERRIDES = 2
FORCE_DISARM = 21196

# Имя предела наклона зависит от версии ArduCopter (4.7+ -> ATC_ANGLE_MAX в градусах,
# 4.5.x -> ANGLE_MAX в сантиградусах).
ANGLE_MAX_NAMES = ("ATC_ANGLE_MAX", "ANGLE_MAX")
ANGLE_MAX_SANE = (5.0, 89.0)

MODE_NAMES = {
    MODE_STABILIZE: "STABILIZE",
    MODE_ACRO: "ACRO",
    MODE_ALT_HOLD: "ALT_HOLD",
    3: "AUTO",
    MODE_GUIDED: "GUIDED",
    MODE_LOITER: "LOITER",
    MODE_RTL: "RTL",
    7: "CIRCLE",
    MODE_LAND: "LAND",
    13: "SPORT",
    14: "FLIP",
    15: "AUTOTUNE",
    MODE_POSHOLD: "POSHOLD",
    MODE_BRAKE: "BRAKE",
    MODE_THROW: "THROW",
    MODE_GUIDED_NOGPS: "GUIDED_NOGPS",
    21: "SMART_RTL",
    25: "SYSTEMID",
}


def mode_name(mode):
    return MODE_NAMES.get(mode, "режим %s" % mode)


# Снижение делается слабее набора: аппарат, падающий в собственную струю,
# портит показания барометра и аэродинамику.
SINK_SCALE = 0.95

# Шаг разбиения непрерывных упражнений (синусоида).
SMOOTH_DT = 0.05

# Автосброс подмены при срабатывании аварийной остановки моторов (CH5 E-Stop).
ESTOP_MOTOR_US = 1050
ESTOP_HOLD_S = 0.25

# Файл-маркер паузы от читалки штрихкодов (real/onboard) и файл команд панели.
DEFAULT_PAUSE_FILE = "/dev/shm/inventory-barcode-pause"
DEFAULT_CMD_FILE = os.environ.get("DRONE_CMD_FILE", "/dev/shm/inventory-command")


def durable_flush(f):
    f.flush()
    os.fsync(f.fileno())


def sync_parent(path):
    if os.name != "posix":
        return
    fd = os.open(os.path.dirname(path) or ".", os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def clamp(v, lim):
    return max(-lim, min(lim, v))


def through_dz(off, add, dz):
    """Отклонение стика от середины, при котором полётник увидит то же, что
    от off, плюс add мкс СВЕРХ мёртвой зоны dz."""
    eff = math.copysign(max(0.0, abs(off) - dz), off) + add
    return 0.0 if eff == 0 else math.copysign(dz + abs(eff), eff)


def plan_for(name, settle, hold, axis="pitch", sine_hz=0.5, cycles=3):
    """Фазы: (длительность, множитель крена, тангажа, газа, имя).

    Упражнения программы испытаний:
      level    п.1 нулевой тест          pitch/roll п.2-3 ступеньки
      doublet  п.5 дублет                sine       п.5 медленная синусоида
      climb    п.6 вертикаль (ALT_HOLD)
      shelf    Э3-Э4 автономный проход вдоль стеллажа (ALT_HOLD, 4 канала)
      motors   стендовая проверка передачи (ВИНТЫ СНЯТЫ)
    """
    if name == "level":
        return [(INF, 0, 0, 0, "ровно")]
    if name == "shelf":
        return [(INF, 0, 0, 0, SHELF)]
    if name == "climb":
        return [
            (settle, 0, 0, 0, "ровно"),
            (hold, 0, 0, +1, "набор"),
            (settle, 0, 0, 0, "ровно"),
            (hold, 0, 0, -SINK_SCALE, "снижение"),
            (settle, 0, 0, 0, "ровно"),
            (INF, 0, 0, 0, "конец"),
        ]

    if name == "motors":
        # ⚠️ СТЕНДОВОЕ упражнение, ВИНТЫ СНЯТЫ.
        corners = [
            (+1, +1, 4, "передний левый"),
            (+1, -1, 3, "задний левый"),
            (-1, -1, 1, "задний правый"),
            (-1, +1, 2, "передний правый"),
        ]
        seg = [(settle, 0, 0, 0, "ровно")]
        for kr, kp, out, place in corners:
            seg.append(
                (
                    hold,
                    kr,
                    kp,
                    0,
                    "крен%+d тангаж%+d -> ждём выход %d (%s)" % (kr, kp, out, place),
                )
            )
        seg.append((settle, 0, 0, 0, "ровно"))
        seg.append((INF, 0, 0, 0, "конец"))
        return seg

    ax = axis if name in ("doublet", "sine") else name
    kr, kp = (1, 0) if ax == "roll" else (0, 1)

    if name == "sine":
        label = "синус %.2f Гц" % sine_hz
        seg = [(settle, 0, 0, 0, "ровно")]
        n = max(1, int(round(cycles / max(sine_hz, 1e-6) / SMOOTH_DT)))
        for i in range(n):
            k = math.sin(2 * math.pi * sine_hz * (i + 0.5) * SMOOTH_DT)
            seg.append((SMOOTH_DT, kr * k, kp * k, 0, label))
        seg.append((settle, 0, 0, 0, "ровно"))
        seg.append((INF, 0, 0, 0, "конец"))
        return seg

    if name == "doublet":
        return [
            (settle, 0, 0, 0, "ровно"),
            (hold, +kr, +kp, 0, "дублет +"),
            (hold, -kr, -kp, 0, "дублет -"),
            (settle, 0, 0, 0, "ровно"),
            (INF, 0, 0, 0, "конец"),
        ]

    return [
        (settle, 0, 0, 0, "ровно"),
        (hold, +kr, +kp, 0, name + " +"),
        (settle, 0, 0, 0, "ровно"),
        (hold, -kr, -kp, 0, name + " -"),
        (settle, 0, 0, 0, "ровно"),
        (INF, 0, 0, 0, "конец"),
    ]


def plan_seconds(plan):
    """Сколько секунд идёт упражнение (бесконечный хвост не считается)."""
    return sum(d for d, _, _, _, _ in plan if d != INF)


def phase_at(plan, t):
    """Фаза плана в момент t секунд от передачи управления."""
    acc = 0.0
    for dur, kr, kp, kt, name in plan:
        acc += dur
        if t < acc:
            return kr, kp, kt, name
    return 0, 0, 0, "конец"


def tilt_deg(roll_rad, pitch_rad):
    """Отклонение оси тяги от вертикали для обычного мультиротора."""
    c = math.cos(roll_rad) * math.cos(pitch_rad)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def read_pause_marker(path, now, ttl):
    """Проверить маркер паузы читалки штрихкодов (файл в /dev/shm или список через запятую).

    Возвращает True, если хотя бы один файл существует, свежий (возраст <= ttl) и его
    содержимое не равно явному '0'/'off'/'false'.
    """
    if not path:
        return False
    if "," in str(path):
        return any(read_pause_marker(p.strip(), now, ttl) for p in str(path).split(",") if p.strip())
    try:
        st = os.stat(path)
    except OSError:
        return False
    age = now - st.st_mtime
    if ttl > 0 and age > ttl:
        return False
    try:
        with open(path, encoding="utf-8") as f:
            txt = f.read().strip().lower()
    except OSError:
        return False
    if txt in ("0", "off", "false", "no"):
        return False
    return True


class ShelfController:
    """Контроллер автономного вертикального прохода вдоль стеллажа (`--do shelf`).

    Подменяет все 4 канала `(1500, 1500, thr_pwm, 1500)` в `RC_CHANNELS_OVERRIDE`:
    пока управление у Pi, стики пилота полностью игнорируются.

    Состояния:
      * `climb`    — подъём по барометру от `alt0` до `alt0 + shelf_top`
      * `pause`    — пауза (вис на `hover_thr`) по сигналу читалки штрихкодов,
                     не дольше `shelf_pause_max` секунд за одну остановку
      * `top_hold` — короткая выдержка наверху перед началом спуска
      * `descend`  — плавный спуск обратно к `alt0`
      * `done`     — возврат завершён, безопасный вис на `hover_thr`

    Защиты:
      * жёсткий потолок `alt0 + shelf_top + shelf_ceiling_margin` всегда
        прекращает набор (и паузу) и немедленно переводит в спуск;
      * потеря барометра (`alt is None`) всегда переводит в безопасный вис
        (`hover_thr`) без обрыва владения;
      * лимит паузы `shelf_pause_max` не даёт зависнуть навсегда при залипшем
        маркере читалки.
    """

    def __init__(self, a, hover_thr=RC_TRIM, dz_thr=0.0, pitch_back_sign=1, dz_pitch=0.0):
        self.a = a
        self.hover_thr = int(round(hover_thr))
        self.dz_thr = float(dz_thr)
        self.dz_pitch = float(dz_pitch)
        self.shelf_top = float(getattr(a, "shelf_top", 2.5))
        self.ceiling_margin = float(getattr(a, "shelf_ceiling_margin", 0.5))
        self.tol = float(getattr(a, "shelf_tol", 0.15))
        self.top_hold = float(getattr(a, "shelf_top_hold", 1.0))
        climb_arg = int(getattr(a, "shelf_climb_us", 0) or 0)
        if climb_arg <= 0:
            climb_arg = int(getattr(a, "deflect_thr", 0) or getattr(a, "deflect", 60))
        self.climb_us = max(1, climb_arg)
        desc_arg = int(getattr(a, "shelf_descend_us", 0) or 0)
        self.descend_us = (
            max(1, desc_arg)
            if desc_arg > 0
            else max(1, int(round(self.climb_us * SINK_SCALE)))
        )
        self.pause_file = getattr(a, "shelf_pause_file", DEFAULT_PAUSE_FILE)
        self.pause_ttl = float(getattr(a, "shelf_pause_ttl", 1.5))
        self.pause_max = float(getattr(a, "shelf_pause_max", 5.0))
        # Опциональный контур удержания дистанции до стеллажа по TF-Luna (выкл. по умолчанию).
        self.dist_target = float(getattr(a, "dist_target", 0.0) or 0.0)
        self.dist_min = float(getattr(a, "dist_min", 1.0) or 0.0)
        self.dist_deadband = float(getattr(a, "dist_deadband", 0.10))
        self.dist_kp = float(getattr(a, "dist_kp", 120.0))
        self.dist_max_us = max(0, int(getattr(a, "dist_max_us", 100)))
        self.dist_retreat_us = max(0, int(getattr(a, "dist_retreat_us", 120)))
        self.dist_slew_us = max(0, int(getattr(a, "dist_slew_us", 30)))
        self.dist_gap_m = max(0.0, float(getattr(a, "dist_gap_m", 0.0) or 0.0))
        sign_arg = int(getattr(a, "dist_pitch_sign", 0) or 0)
        self.pitch_back_sign = sign_arg if sign_arg in (-1, 1) else (1 if pitch_back_sign >= 0 else -1)
        # Опциональный контролируемый боковой переход к соседней колонке (выкл. по умолчанию).
        self.shift_sec = max(0.0, float(getattr(a, "shelf_shift_sec", 0.0) or 0.0))
        self.shift_us = int(getattr(a, "shelf_shift_us", 0) or 0)
        self.reset()

    def reset(self):
        self.alt0 = None
        self.state = "climb"
        self.phase = "стеллаж: подъём"
        self.event = None
        self._resume_state = "climb"
        self._pause_t0 = None
        self._pause_blocked = False
        self._top_t0 = None
        self._shift_t0 = None
        self._pitch_off = 0.0
        self._dist_guard = False
        self._dist_hist = []

    def pop_event(self):
        ev, self.event = self.event, None
        return ev

    def _thr_cmd(self, delta_us):
        if delta_us == 0:
            return self.hover_thr
        if self.dz_thr > 0:
            return int(round(self.hover_thr + through_dz(0.0, float(delta_us), self.dz_thr)))
        return int(round(self.hover_thr + delta_us))

    def _pause_requested(self, t, st):
        explicit = st.get("shelf_pause")
        if explicit is not None:
            return bool(explicit)
        return read_pause_marker(self.pause_file, t, self.pause_ttl)

    def _pitch_for_distance(self, st):
        """Подстройка `ch2` (pitch) по TF-Luna и защита `< dist_min`.

        Возвращает `(pitch_pwm, guard_active, guard_event)`.
        При `--dist-target <= 0` контур полностью выключен (`pitch_pwm = 1500`).
        При пропадании `DISTANCE_SENSOR` (`dist_front is None`) немедленно
        возвращает безопасный `pitch_pwm = 1500`.
        """
        if self.dist_target <= 0.0:
            self._pitch_off = 0.0
            self._dist_guard = False
            self._dist_hist = []
            return RC_TRIM, False, None

        dist = st.get("dist_front")
        if dist is None:
            self._pitch_off = 0.0
            self._dist_guard = False
            self._dist_hist = []
            return RC_TRIM, False, None

        dist = float(dist)
        guard_event = None
        if self.dist_min > 0.0:
            if not self._dist_guard and dist < self.dist_min:
                self._dist_guard = True
                guard_event = (
                    "стеллаж: ЗАЩИТА дистанции %.2f м < %.2f м -> стоп и отход"
                    % (dist, self.dist_min)
                )
            elif self._dist_guard and dist >= self.dist_min + DIST_GUARD_HYST_M:
                self._dist_guard = False
                guard_event = (
                    "стеллаж: дистанция восстановлена (%.2f м) -> продолжаю" % dist
                )

        if self._dist_guard:
            target_off = float(self.pitch_back_sign * self.dist_retreat_us)
        elif self.dist_gap_m > 0.0 and dist > self.dist_target + self.dist_gap_m:
            # Луч TF-Luna прошёл в просвет между полками/коробами — держим точку (pitch=1500),
            # не ныряя вперёд к стеллажу и не засоряя медианный буфер.
            target_off = 0.0
        else:
            # Медиана по 3 отсчётам сглаживает просветы между коробами стеллажа
            # без задержки аварийной защиты (защита выше смотрит на сырой dist).
            self._dist_hist.append(dist)
            if len(self._dist_hist) > 3:
                self._dist_hist.pop(0)
            dist_f = sorted(self._dist_hist)[len(self._dist_hist) // 2]
            err = self.dist_target - dist_f
            if abs(err) <= self.dist_deadband:
                target_off = 0.0
            else:
                eff = math.copysign(abs(err) - self.dist_deadband, err)
                raw_off = self.pitch_back_sign * eff * self.dist_kp
                if self.dz_pitch > 0.0:
                    raw_off = through_dz(0.0, raw_off, self.dz_pitch)
                target_off = clamp(raw_off, float(self.dist_max_us))

        if self.dist_slew_us > 0:
            self._pitch_off += clamp(target_off - self._pitch_off, float(self.dist_slew_us))
        else:
            self._pitch_off = target_off
        lim = float(max(self.dist_max_us, self.dist_retreat_us))
        self._pitch_off = clamp(self._pitch_off, lim)
        return int(round(RC_TRIM + self._pitch_off)), self._dist_guard, guard_event

    def sticks(self, t, st):
        """Вернуть полную 4-канальную команду `(roll, pitch, thr, yaw)` (стики пилота игнорируются)."""
        pitch_pwm, dist_guard, guard_ev = self._pitch_for_distance(st)
        if guard_ev:
            self.event = guard_ev

        alt = st.get("alt")
        if alt is None:
            self.phase = (
                "стеллаж: защита дистанции (<%.1f м)" % self.dist_min
                if dist_guard
                else "стеллаж: нет барометра (вис)"
            )
            return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)

        if self.alt0 is None:
            self.alt0 = float(alt)

        target_top = self.alt0 + self.shelf_top
        hard_ceiling = target_top + self.ceiling_margin
        pause_req = self._pause_requested(t, st)
        if not pause_req:
            self._pause_blocked = False

        # Жёсткий потолок старше любой фазы, любой паузы читалки и защиты дистанции.
        if alt >= hard_ceiling and self.state not in ("descend", "shift", "done"):
            self.state = "descend"
            self._pause_t0 = None
            self.phase = "стеллаж: потолок -> спуск"
            self.event = (
                "стеллаж: жёсткий потолок %.2f м (предел %.2f м) -> спуск"
                % (alt, hard_ceiling)
            )
            return (RC_TRIM, pitch_pwm, self._thr_cmd(-self.descend_us), RC_TRIM)

        # Защита от опасного сближения со стеллажом (< dist_min): стоп вертикали + мягкий отход.
        if dist_guard:
            self.phase = "стеллаж: защита дистанции (<%.1f м)" % self.dist_min
            return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)

        if self.state == "done":
            self.phase = "стеллаж: завершён (вис)"
            return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)

        if self.state == "shift":
            if self._shift_t0 is None:
                self._shift_t0 = t
            if t - self._shift_t0 >= self.shift_sec:
                self.state = "done"
                self.phase = "стеллаж: завершён (вис)"
                self.event = "стеллаж: переход к соседней колонке завершён"
                return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)
            self.phase = "стеллаж: переход к колонке"
            return (int(round(RC_TRIM + self.shift_us)), pitch_pwm, self.hover_thr, RC_TRIM)

        if self.state == "pause":
            if not pause_req:
                self.state = self._resume_state
                self._pause_t0 = None
                self.event = "стеллаж: пауза снята -> продолжаю"
            elif self.pause_max > 0 and (t - self._pause_t0) >= self.pause_max:
                self.state = self._resume_state
                self._pause_t0 = None
                self._pause_blocked = True
                self.event = (
                    "стеллаж: лимит паузы %.1f с исчерпан -> продолжаю" % self.pause_max
                )
            else:
                self.phase = "стеллаж: пауза (штрихкод)"
                return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)

        if self.state == "climb":
            if alt >= target_top - self.tol:
                if self.top_hold > 0:
                    self.state = "top_hold"
                    self._top_t0 = t
                    self.phase = "стеллаж: верх"
                    self.event = "стеллаж: достигнут верх %.2f м" % alt
                    return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)
                self.state = "descend"
                self.phase = "стеллаж: спуск"
                self.event = "стеллаж: достигнут верх %.2f м -> спуск" % alt
                return (RC_TRIM, pitch_pwm, self._thr_cmd(-self.descend_us), RC_TRIM)
            if pause_req and not self._pause_blocked:
                self._resume_state = "climb"
                self.state = "pause"
                self._pause_t0 = t
                self.phase = "стеллаж: пауза (штрихкод)"
                self.event = "стеллаж: пауза по сигналу читалки (%.2f м)" % alt
                return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)
            self.phase = "стеллаж: подъём"
            return (RC_TRIM, pitch_pwm, self._thr_cmd(+self.climb_us), RC_TRIM)

        if self.state == "top_hold":
            if self._top_t0 is None:
                self._top_t0 = t
            if t - self._top_t0 >= self.top_hold:
                self.state = "descend"
                self.phase = "стеллаж: спуск"
                self.event = "стеллаж: начинаю спуск к %.2f м" % self.alt0
                return (RC_TRIM, pitch_pwm, self._thr_cmd(-self.descend_us), RC_TRIM)
            self.phase = "стеллаж: верх"
            return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)

        if self.state == "descend":
            if alt <= self.alt0 + self.tol:
                if self.shift_sec > 0.0 and self.shift_us != 0:
                    self.state = "shift"
                    self._shift_t0 = t
                    self.phase = "стеллаж: переход к колонке"
                    self.event = (
                        "стеллаж: возврат к %.2f м -> переход к соседней колонке (%.1f с)"
                        % (alt, self.shift_sec)
                    )
                    return (int(round(RC_TRIM + self.shift_us)), pitch_pwm, self.hover_thr, RC_TRIM)
                self.state = "done"
                self.phase = "стеллаж: завершён (вис)"
                self.event = "стеллаж: возврат к исходной высоте %.2f м" % alt
                return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)
            if pause_req and not self._pause_blocked and alt < hard_ceiling:
                self._resume_state = "descend"
                self.state = "pause"
                self._pause_t0 = t
                self.phase = "стеллаж: пауза (штрихкод)"
                self.event = "стеллаж: пауза на спуске (%.2f м)" % alt
                return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)
            self.phase = "стеллаж: спуск"
            return (RC_TRIM, pitch_pwm, self._thr_cmd(-self.descend_us), RC_TRIM)

        self.phase = "стеллаж: завершён (вис)"
        return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)


class Supervisor:
    """Решает, кто сейчас управляет, и что подавать на стики.

    Вынесен из главного цикла, чтобы проверяться без железа: вход — только
    числа, выход — команда и текст события. Команда бывает трёх видов:
    None (ничего не делать), RELEASE (снять подмену) или четвёрка мкс.
    """

    def __init__(self, a, hover_thr=RC_TRIM, dz=(0.0, 0.0, 0.0), pitch_back_sign=1):
        self.a = a
        self.plan = plan_for(
            a.do,
            a.settle,
            a.hold,
            getattr(a, "axis", "pitch"),
            getattr(a, "sine_hz", 0.5),
            getattr(a, "cycles", 3),
        )
        self.hover_thr = hover_thr
        dz_thr = dz[1] if isinstance(dz, (tuple, list)) else float(dz)
        dz_pitch = dz[0] if isinstance(dz, (tuple, list)) and len(dz) > 0 else 0.0
        dz_roll = dz[2] if isinstance(dz, (tuple, list)) and len(dz) > 2 else 0.0
        if a.do == "shelf":
            shelf_mode = str(getattr(a, "shelf_mode", "snake") or "snake")
            n_sections = int(getattr(a, "shelf_sections", 1) or 1)
            aruco_file = str(getattr(a, "aruco_file", "") or "")
            if shelf_mode == "corridor":
                from warehouse_mission import CorridorShelfController

                self.shelf = CorridorShelfController(
                    a,
                    hover_thr=hover_thr,
                    dz_thr=dz_thr,
                    pitch_back_sign=pitch_back_sign,
                    dz_pitch=dz_pitch,
                    dz_roll=dz_roll,
                    read_pause_fn=read_pause_marker,
                )
            elif n_sections > 1 or aruco_file:
                from warehouse_mission import SnakeShelfController

                self.shelf = SnakeShelfController(
                    a,
                    hover_thr=hover_thr,
                    dz_thr=dz_thr,
                    pitch_back_sign=pitch_back_sign,
                    dz_pitch=dz_pitch,
                    dz_roll=dz_roll,
                    read_pause_fn=read_pause_marker,
                )
            else:
                self.shelf = ShelfController(
                    a,
                    hover_thr=hover_thr,
                    dz_thr=dz_thr,
                    pitch_back_sign=pitch_back_sign,
                    dz_pitch=dz_pitch,
                )
        else:
            self.shelf = None
        self.deflect_thr = getattr(a, "deflect_thr", 0) or a.deflect
        self.go_ch = getattr(a, "go_ch", 0)
        self.go_wait = getattr(a, "go_wait", 0.0)
        self.go_ok = False
        self.go_low = False
        self.t_go = 0.0
        self.t_wait = 0.0
        self.pi_rules = False
        self.operator_pi = False
        self.t_take = 0.0
        self.base = None
        self.mode_at_take = None
        self.armed_at_take = False
        self.blocked = False
        self.phase = ""
        self.refused = ""
        self._t_estop = None

    def switch_up(self, st):
        """Гистерезис: берём выше sw_hi, отдаём ниже sw_lo, между — как было."""
        sw = st["sw"]
        if sw is None:
            return False
        if sw >= self.a.sw_hi:
            return True
        if sw <= self.a.sw_lo:
            return False
        return self.pi_rules

    def go_up(self, st):
        """Тумблер «выполняй» вверху? Гистерезис тот же, что и у передачи."""
        if self.go_ch <= 0:
            return False
        go = st.get("go")
        if go is None:
            return False
        if go >= self.a.go_hi:
            return True
        if go <= self.a.go_lo:
            return False
        return self.go_ok

    def _phase(self, t):
        """Что подавать на стики: ожидание щелчка или упражнение."""
        if not self.go_ok:
            return 0, 0, 0, "ровно, жду ch%d" % self.go_ch
        return phase_at(self.plan, t - self.t_go)

    def headless_allowed(self, st):
        """Управление страницей, пока живой пульт не имеет приоритет."""
        return (
            getattr(self.a, "allow_no_rc", False)
            and self.operator_pi
            and (st.get("rc_health") is not True or not st.get("sw"))
        )

    def why_not_take(self, st):
        """Причина не брать управление, или None."""
        take_mode = getattr(self.a, "take_mode", "any")
        allow_loiter = take_mode in ("loiter", "alt_or_loiter")
        if self.headless_allowed(st):
            if not st.get("armed"):
                return "страница ждёт ARM"
            allowed_hl = (MODE_ALT_HOLD, MODE_LOITER) if allow_loiter else (MODE_ALT_HOLD,)
            if st["mode"] not in allowed_hl:
                return (
                    "страница требует ALT_HOLD/LOITER"
                    if allow_loiter
                    else "страница требует ALT_HOLD"
                )
            return None
        allowed_pi = PI_MODES + (MODE_LOITER,) if allow_loiter else PI_MODES
        if st["mode"] not in allowed_pi:
            return "%s — не мультироторный режим" % mode_name(st["mode"])
        if take_mode == "alt_hold" and st["mode"] != MODE_ALT_HOLD:
            return (
                "%s — в полёте передача только в ALT_HOLD"
                " (на стенде --take-mode any)" % mode_name(st["mode"])
            )
        if take_mode == "loiter" and st["mode"] != MODE_LOITER:
            return "%s — передача разрешена только в LOITER (--take-mode loiter)" % mode_name(
                st["mode"]
            )
        if take_mode == "alt_or_loiter" and st["mode"] not in (MODE_ALT_HOLD, MODE_LOITER):
            return "%s — передача разрешена только в ALT_HOLD или LOITER" % mode_name(
                st["mode"]
            )
        vert_modes = (MODE_ALT_HOLD, MODE_LOITER) if allow_loiter else (MODE_ALT_HOLD,)
        if self.a.do in ("climb", "shelf") and st["mode"] not in vert_modes:
            return "упражнение %s только в ALT_HOLD (в %s стик газа — тяга)" % (
                self.a.do,
                mode_name(st["mode"]),
            )
        if st.get("rc_health") is False:
            return "полётник не видит пульт (RC failsafe)"
        for key in ("roll_in", "pitch_in", "yaw_in", "thr_in"):
            if st[key] is None:
                return "положение стиков пилота неизвестно"
        return None

    def guard(self, st):
        """Причина немедленно отдать управление пилоту, или None."""
        a = self.a
        if st["att_age"] is None or st["att_age"] > a.tel_timeout:
            return "телеметрия ATTITUDE молчит"
        if st.get("rc_health") is False and not self.headless_allowed(st):
            return "полётник потерял пульт (RC failsafe)"
        if st.get("echo") is False:
            return "подмена не подтверждается эхом RC_CHANNELS"
        if st["tilt"] is not None and st["tilt"] > a.max_angle:
            return "наклон %.0f° > %.0f°" % (st["tilt"], a.max_angle)
        if st["rate"] is not None and st["rate"] > a.max_rate:
            return "скорость %.0f°/с > %.0f°/с" % (st["rate"], a.max_rate)
        if st["volts"] is not None and 0 < st["volts"] < a.min_volt:
            return "напряжение %.2f В < %.2f В" % (st["volts"], a.min_volt)
        return None

    def _give_back(self, event, block):
        self.pi_rules = False
        self.base = None
        self.phase = ""
        self.blocked = block
        self.armed_at_take = False
        self._t_estop = None
        if self.shelf is not None:
            self.shelf.reset()
        return RELEASE, event

    def step(self, t, st):
        """Один шаг. st: sw, go, mode, roll_in, pitch_in, yaw_in, thr_in,
        tilt, rate, volts, rc_age, att_age (+ alt, outs, shelf_pause).
        """
        a = self.a
        fresh = st["rc_age"] is not None and st["rc_age"] <= a.rc_timeout
        want = self.headless_allowed(st) or (fresh and self.switch_up(st))

        if not want:
            out, event = None, None
            if self.pi_rules:
                out, event = self._give_back(
                    "ВОЗВРАЩЕНО ПИЛОТУ"
                    if fresh
                    else "ВОЗВРАЩЕНО: молчит линия FC<->Pi",
                    not fresh,
                )
            if fresh and st["sw"] is not None and st["sw"] <= a.sw_lo:
                if self.blocked:
                    event = event or "блокировка снята, тумблер у пилота"
                self.blocked = False
                self.refused = ""
            return out, event

        if self.blocked:
            return None, None

        if not self.pi_rules:
            why = self.why_not_take(st)
            if why is not None:
                event = None
                if why != self.refused:
                    self.refused = why
                    event = "НЕ БЕРУ: %s" % why
                return None, event
            self.refused = ""
            if self.headless_allowed(st):
                self.base = (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)
            else:
                thr = (
                    self.hover_thr
                    if st["mode"] in (MODE_ALT_HOLD, MODE_LOITER)
                    else st["thr_in"]
                )
                self.base = (st["roll_in"], st["pitch_in"], thr, st["yaw_in"])
            self.mode_at_take = st["mode"]
            self.armed_at_take = bool(st.get("armed"))
            self.pi_rules = True
            self.t_take = t
            self.t_wait = t
            self.go_ok = self.go_ch <= 0
            self.go_low = not self.go_up(st)
            self.t_go = t
            self._t_estop = None
            if self.shelf is not None:
                self.shelf.reset()
            kr, kp, kt, phase = self._phase(t)
            cmd = self._command(t, st, kr, kp, kt, phase)
            self.phase = self.shelf.phase if (self.shelf is not None and phase == SHELF) else phase
            return cmd, "ПРИНЯТО Pi (%s, стики %d/%d/%d/%d)" % (
                mode_name(st["mode"]),
                self.base[0],
                self.base[1],
                self.base[2],
                self.base[3],
            )

        if st["mode"] != self.mode_at_take:
            return self._give_back(
                "СБРОС: режим сменён %s -> %s — управление у пилота"
                % (mode_name(self.mode_at_take), mode_name(st["mode"])),
                True,
            )

        if st.get("armed"):
            self.armed_at_take = True
        elif self.armed_at_take:
            return self._give_back(
                "СБРОС: аппарат разоружён (DISARM) — управление у пилота",
                True,
            )

        why = self.guard(st)
        outs = st.get("outs")
        if (
            why is None
            and a.do != "motors"
            and st.get("armed")
            and outs
            and len(outs) == 4
            and all(0 < o <= ESTOP_MOTOR_US for o in outs)
        ):
            if self._t_estop is None:
                self._t_estop = t
            elif t - self._t_estop >= ESTOP_HOLD_S:
                why = "моторы остановлены (E-Stop)"
        else:
            self._t_estop = None
        if (
            why is None
            and a.max_sec > 0
            and t - self.t_take > a.max_sec
            and not self.headless_allowed(st)
        ):
            why = "выдержка %.0f с истекла" % a.max_sec
        if why is not None:
            return self._give_back("СБРОС: %s — управление у пилота" % why, True)

        event = self._go_step(t, st)
        if (
            self.go_ch > 0
            and not self.go_ok
            and self.go_wait > 0
            and t - self.t_wait > self.go_wait
        ):
            return self._give_back(
                "СБРОС: упражнение не разрешили за %.0f с — управление у пилота"
                % self.go_wait,
                True,
            )

        kr, kp, kt, name = self._phase(t)
        cmd = self._command(t, st, kr, kp, kt, name)
        if self.shelf is not None and name == SHELF:
            name = self.shelf.phase
            ev_sh = self.shelf.pop_event()
            if ev_sh:
                event = event or ev_sh
        if name != self.phase:
            self.phase = name
            event = event or "фаза: %s" % name
        return cmd, event

    def _go_step(self, t, st):
        """Второй тумблер (ch8): вверх — начать упражнение, вниз — ровно."""
        if self.go_ch <= 0:
            return None
        if not self.go_up(st):
            self.go_low = True
            if self.go_ok:
                self.go_ok = False
                self.t_wait = t
                if self.shelf is not None:
                    self.shelf.reset()
                return "упражнение отменено, держу ровно"
            return None
        if self.go_low and not self.go_ok:
            self.go_low = False
            self.go_ok = True
            self.t_go = t
            if self.shelf is not None:
                self.shelf.reset()
            return "ПОШЛО упражнение: %s" % self.a.do
        return None

    def _command(self, t, st, kr, kp, kt, phase):
        if phase == SHELF and self.shelf is not None:
            return self.shelf.sticks(t, st)
        if self.shelf is not None:
            self.shelf.reset()
            # В режиме --do shelf даже в ожидании go_ch держим все 4 канала (стики пилота игнорируются).
            return (RC_TRIM, RC_TRIM, int(round(self.hover_thr)), RC_TRIM)
        return self._sticks(kr, kp, kt)

    def _sticks(self, kr, kp, kt):
        """Команда в мкс = стики пилота на момент передачи + отклонение фазы."""
        return (
            int(round(self.base[0] + kr * self.a.deflect)),
            int(round(self.base[1] + kp * self.a.deflect)),
            int(round(self.base[2] + kt * self.deflect_thr)),
            self.base[3],
        )


# Обратная связь пилоту звуком (--tune).
TUNE_REFUSE = "MFT200L16>CC"
TUNE_BACK = "MFT200L16>C"


def play_tune(m, mml):
    """Пискнуть полётником. Молча пропускаем, если прошивка не поддерживает."""
    try:
        m.mav.play_tune_send(m.target_system, m.target_component, mml.encode(), b"")
    except Exception:
        pass


class EchoWatch:
    """Подтверждение, что подмена реально ДЕЙСТВУЕТ, а не просто отправлена.

    Проверяет эхо и отличие от базы по всем активным (ненулевым) каналам
    команды: в `--do shelf` и остальных режимах активны все 4 канала (ch1..4).
    """

    MIN_DIFF = 20  # мкс

    def __init__(self, window=1.0):
        self.window = window
        self.sent = []
        self.testable = None
        self.ok = None

    def reset(self):
        self.sent = []
        self.testable = None
        self.ok = None

    def sent_cmd(self, t, cmd, base):
        self.sent = [(ts, c) for ts, c in self.sent if t - ts <= self.window]
        cmd_t = tuple(cmd)
        self.sent.append((t, cmd_t))
        if base is not None:
            diffs = [abs(c - b) for c, b in zip(cmd_t, base) if c != 0]
            if diffs and max(diffs) >= self.MIN_DIFF:
                if self.testable is None:
                    self.testable = t

    @staticmethod
    def _matches(chans, cmd):
        active = [(ch, c) for ch, c in zip(chans, cmd) if c != 0]
        return bool(active) and all(ch == c for ch, c in active)

    def saw(self, t, chans):
        """chans — каналы 1-4 из RC_CHANNELS."""
        for _, c in self.sent:
            if self._matches(chans, c):
                self.ok = True
                self.testable = None
                return
        if self.testable is not None and t - self.testable > self.window:
            self.ok = False

    def status(self):
        return self.ok


class OperatorCommands:
    """Запросы панели из одного процесса, который владеет UART."""

    def __init__(self, path=DEFAULT_CMD_FILE):
        self.path = path
        self.seen = self._signature()

    def _signature(self):
        try:
            st = os.stat(self.path)
            with open(self.path, encoding="utf-8") as f:
                return st.st_mtime_ns, f.read()
        except OSError:
            return None

    def take(self):
        seen = self._signature()
        if seen is None or seen == self.seen:
            return None
        self.seen = seen
        return seen[1].strip().upper()


def release_now(m, tries=2):
    """Снять подмену немедленно, НЕ блокируя цикл (без sleep)."""
    for _ in range(tries):
        m.mav.rc_channels_override_send(
            m.target_system, m.target_component, 0, 0, 0, 0, 0, 0, 0, 0
        )


def preflight(m, a):
    """Проверки до первого щелчка. Возвращает измеренную частоту RC_CHANNELS."""
    ovr_t = get_param(m, "RC_OVERRIDE_TIME")
    ok = ovr_t is not None and 0 < ovr_t <= a.max_override_time
    if ovr_t is None:
        print("🔴 RC_OVERRIDE_TIME не читается: в этой прошивке его нет или")
        print("   связь молчит. Без него подмена НЕ протухнет сама, и зависший")
        print("   Pi оставит пилота без стиков навсегда.")
    elif not ok:
        print(
            "🔴 RC_OVERRIDE_TIME=%.1f с — вне разумного (0..%.1f]."
            % (ovr_t, a.max_override_time)
        )
        print("   0 = таймаута нет вовсе; большое значение = пилот ждёт стики.")
    else:
        print("страховка: RC_OVERRIDE_TIME=%.1f с" % ovr_t)
    if not ok:
        if not a.allow_no_timeout:
            print("   Отказываюсь работать. Осознанно — ключ --allow-no-timeout.")
            sys.exit(5)
        print("   ПРОДОЛЖАЮ по --allow-no-timeout: линия обороны одна.")

    opts = get_param(m, "RC_OPTIONS")
    if opts is None:
        print("⚠️ RC_OPTIONS не прочитался — проверьте: fpv_params.py check")
    elif int(round(opts)) & RC_OPT_IGNORE_OVERRIDES:
        print(
            "🔴 RC_OPTIONS=%d: поднят бит %d — полётник ИГНОРИРУЕТ подмену."
            % (int(round(opts)), RC_OPT_IGNORE_OVERRIDES)
        )
        print(
            "   Скрипт слал бы команды в никуда. Снять бит: RC_OPTIONS=%d"
            % (int(round(opts)) & ~RC_OPT_IGNORE_OVERRIDES)
        )
        sys.exit(4)
    else:
        print("подмена разрешена: RC_OPTIONS=%d" % int(round(opts)))

    if a.sw_ch <= 4:
        print("🔴 канал тумблера %d — это стик (1-4), Pi сам его подменяет." % a.sw_ch)
        print("   Тумблер держал бы собственное значение. Выбрать канал 5 и выше.")
        sys.exit(4)

    fl_ch = get_param(m, "FLTMODE_CH")
    if fl_ch is not None and int(round(fl_ch)) == a.sw_ch:
        print("🔴 канал тумблера %d совпадает с каналом режимов FLTMODE_CH." % a.sw_ch)
        print("   Щелчок менял бы и режим тоже, а смена режима возвращает")
        print("   управление пилоту — передача не заработала бы никогда.")
        sys.exit(4)

    opt = get_param(m, "RC%d_OPTION" % a.sw_ch)
    if opt is not None and abs(opt) > 0.5:
        print(
            "🔴 RC%d_OPTION=%d: на канале тумблера висит функция полётника."
            % (a.sw_ch, int(round(opt)))
        )
        print("   Щелчок делал бы две вещи сразу. Обнулить или взять другой канал.")
        sys.exit(4)

    if a.go_ch > 0:
        if a.go_ch == a.sw_ch:
            print("🔴 канал упражнения %d совпадает с каналом передачи." % a.go_ch)
            sys.exit(4)
        if a.go_ch <= 4:
            print(
                "🔴 канал упражнения %d — это стик (1-4), Pi сам его подменяет."
                % a.go_ch
            )
            sys.exit(4)
        if fl_ch is not None and int(round(fl_ch)) == a.go_ch:
            print(
                "🔴 канал упражнения %d совпадает с каналом режимов FLTMODE_CH."
                % a.go_ch
            )
            sys.exit(4)
        opt_go = get_param(m, "RC%d_OPTION" % a.go_ch)
        if opt_go is not None and abs(opt_go) > 0.5:
            print(
                "🔴 RC%d_OPTION=%d: на канале упражнения висит функция полётника."
                % (a.go_ch, int(round(opt_go)))
            )
            sys.exit(4)

    for name, want in (
        ("RCMAP_ROLL", 1),
        ("RCMAP_PITCH", 2),
        ("RCMAP_THROTTLE", 3),
        ("RCMAP_YAW", 4),
    ):
        v = get_param(m, name)
        if v is None:
            print("⚠️ %s не прочитался — проверьте: fpv_params.py check" % name)
        elif int(round(v)) != want:
            print(
                "🔴 %s=%d, а подмена шлёт эту ось в канал %d."
                % (name, int(round(v)), want)
            )
            print("   Командовались бы не те оси. Вернуть стандартную раскладку.")
            sys.exit(4)

    print("слушаю RC_CHANNELS %.1f с..." % a.rc_probe)
    t0 = time.time()
    n = 0
    lo = hi = None
    chancount = 0
    go_hi = None
    while time.time() - t0 < a.rc_probe:
        msg = m.recv_match(type="RC_CHANNELS", blocking=True, timeout=2)
        if msg is None:
            break
        n += 1
        chancount = max(chancount, getattr(msg, "chancount", 0))
        sw = getattr(msg, "chan%d_raw" % a.sw_ch, 0)
        lo = sw if lo is None else min(lo, sw)
        hi = sw if hi is None else max(hi, sw)
        if a.go_ch > 0:
            go = getattr(msg, "chan%d_raw" % a.go_ch, 0)
            go_hi = go if go_hi is None else max(go_hi, go)
    if n == 0 and not getattr(a, "allow_no_rc", False):
        print("🔴 RC_CHANNELS не приходит. Приёмник не подключён, пульт выключен")
        print("   или порт приёмника не переведён в RCIN (SERIALx_PROTOCOL=23).")
        sys.exit(4)

    rate = n / max(time.time() - t0, 1e-9)
    print(
        "RC_CHANNELS: %.1f Гц, каналов %d — щелчок будет виден не позже %d мс"
        % (rate, chancount, int(1000.0 / max(rate, 1.0)))
    )
    if getattr(a, "allow_no_rc", False) and (chancount == 0 or hi == 0):
        print("⚠️ пульт не обнаружен: разрешено управление СТРАНИЦЕЙ по --allow-no-rc.")
        print("   При появлении живого пульта он имеет приоритет.")
        return rate
    if chancount and a.sw_ch > chancount:
        print(
            "🔴 канал тумблера %d, а пульт отдаёт только %d каналов."
            % (a.sw_ch, chancount)
        )
        print("   Найти рабочий канал: fpv_handoff.py --scan")
        sys.exit(4)
    if hi == 0:
        print("🔴 канал %d молчит (всё время 0) — он не передаётся." % a.sw_ch)
        print("   Молчащий канал неотличим от нижнего положения тумблера.")
        print("   Найти рабочий канал: fpv_handoff.py --scan")
        sys.exit(4)
    if a.go_ch > 0:
        if chancount and a.go_ch > chancount:
            print(
                "🔴 канал упражнения %d, а пульт отдаёт только %d каналов."
                % (a.go_ch, chancount)
            )
            sys.exit(4)
        if go_hi == 0:
            print("🔴 канал упражнения %d молчит (всё время 0)." % a.go_ch)
            sys.exit(4)

    t0 = time.time()
    said = 0.0
    while True:
        msg = m.recv_match(type="RC_CHANNELS", blocking=True, timeout=2)
        if msg is not None:
            sw = getattr(msg, "chan%d_raw" % a.sw_ch, 0)
            go = getattr(msg, "chan%d_raw" % a.go_ch, 0) if a.go_ch > 0 else None
            if sw <= a.sw_lo and (go is None or go <= a.go_lo):
                print(
                    "тумблер у пилота (%d мкс)%s — готов."
                    % (sw, "" if go is None else ", упражнение внизу (%d мкс)" % go)
                )
                return rate
            if time.time() - said > 2.0:
                said = time.time()
                if sw > a.sw_lo:
                    print(
                        "⚠️ тумблер в положении Pi (%d мкс) — верните пилоту" % sw
                    )
                else:
                    print(
                        "⚠️ тумблер упражнения ch%d поднят (%d мкс) — опустите"
                        % (a.go_ch, go)
                    )
        if time.time() - t0 > a.start_timeout:
            print("🔴 тумблер так и не вернули пилоту за %.0f с." % a.start_timeout)
            sys.exit(4)


def angle_limit(m, a):
    """Порог по наклону: берётся с полётника (ATC_ANGLE_MAX или ANGLE_MAX)."""
    name = None
    raw = None
    for candidate in ANGLE_MAX_NAMES:
        raw = get_param(m, candidate)
        if raw is not None:
            name = candidate
            break
    if name is None:
        if a.max_angle <= 0:
            print(
                "🔴 предел наклона не читается ни как %s."
                % ", ни как ".join(ANGLE_MAX_NAMES)
            )
            print("   Порог брать неоткуда. Задать ключом --max-angle осознанно.")
            sys.exit(4)
        print("⚠️ предел наклона не читается — порог %.0f° взят из ключа." % a.max_angle)
        return a.max_angle
    lo, hi = ANGLE_MAX_SANE
    if lo <= raw <= hi:
        v, units = raw, "градусы"
    elif lo * 100 <= raw <= hi * 100:
        v, units = raw / 100.0, "сантиградусы"
    else:
        print(
            "🔴 %s=%.1f — не похоже ни на градусы (%.0f..%.0f), ни на"
            % (name, raw, lo, hi)
        )
        print("   сантиградусы. Задать --max-angle руками.")
        sys.exit(4)
    if a.max_angle <= 0:
        print("порог наклона: %.0f° (%s=%.0f с борта, %s)" % (v, name, raw, units))
        return v
    if a.max_angle < v:
        print(
            "🔴 --max-angle %.0f° МЕНЬШЕ %s %.0f° с борта."
            % (a.max_angle, name, v)
        )
        print("   Порог сработал бы на законном манёвре.")
        sys.exit(4)
    print("порог наклона: %.0f° (задан ключом; %s=%.0f°)" % (a.max_angle, name, v))
    return a.max_angle


def deadline(a, sup):
    """Необязательный предел владения для отдельных испытаний."""
    need = plan_seconds(sup.plan)
    wait_sec = a.go_wait if a.go_ch > 0 else 0.0
    need += wait_sec
    if a.max_sec < 0:
        a.max_sec = need + a.grace
    if a.max_sec <= 0:
        print("предел владения: выключен — Pi управляет до CH6 вниз.")
        print("⚠️ Потеря пульта под подменой не видна ни Pi, ни полётнику;")
        print("   автоматического возврата по времени не будет.")
        return
    if a.max_sec < need:
        print(
            "⚠️ --max-sec %.0f с меньше владения целиком (%.0f с) — не доиграет."
            % (a.max_sec, need)
        )
    elif a.max_sec > need + a.grace * 3:
        print(
            "⚠️ --max-sec %.0f с при упражнении %.0f с: столько времени Pi"
            % (a.max_sec, need)
        )
        print("   будет рулить, если пилот потеряет пульт в этот момент.")
    print(
        "предел владения: %.0f с (ожидание %.0f + упражнение %.0f)"
        % (a.max_sec, wait_sec, need - wait_sec)
    )


def warn_if_bridge():
    """Предупредить, если линк идёт по TCP/UDP (сетевой мост с watchdog)."""
    addr = fc_address() or ""
    if addr.startswith(("tcp:", "udp:")):
        print("=" * 70)
        print("🔴 DRONE_FC/SLING_FC=%s — похоже на сетевой мост с watchdog." % addr)
        print("   Его watchdog разоружает ВЗВЕДЁННЫЙ аппарат после 3 с молчания")
        print("   клиента. Пока управляет пилот, этот скрипт молчит — в воздухе")
        print("   это означало бы disarm и падение.")
        print("   На Orange Pi 5B подключаться напрямую: DRONE_FC=/dev/ttyS0")
        print("   Через мост допустимо ТОЛЬКО на разоружённом аппарате.")
        print("=" * 70)


def hover_throttle(m, override):
    """Середина диапазона газа — то, что в ALT_HOLD означает «держать высоту»."""
    if override:
        print("газ висения: %d (задан вручную)" % override)
        return override
    lo = get_param(m, "RC3_MIN")
    hi = get_param(m, "RC3_MAX")
    if lo is None or hi is None:
        print(
            "газ висения: %d (RC3_MIN/MAX не прочитались, взята константа)" % RC_TRIM
        )
        return RC_TRIM
    mid = int((lo + hi) / 2)
    print("газ висения: %d (середина RC3_MIN=%d..RC3_MAX=%d)" % (mid, lo, hi))
    return mid


def throttle_dz_us(m):
    """Мёртвая зона газа THR_DZ в микросекундах (0.0 если не прочиталась)."""
    dz = get_param(m, "THR_DZ")
    if dz is None:
        return 0.0
    lo = get_param(m, "RC3_MIN")
    hi = get_param(m, "RC3_MAX")
    half = (hi - lo) / 2.0 if lo is not None and hi is not None else 500.0
    dz_us = dz * 2.0 * half / 1000.0
    print("мёртвая зона газа THR_DZ: %.0f мкс" % dz_us)
    return dz_us


def pitch_dz_us(m):
    """Мёртвая зона тангажа RC2_DZ в микросекундах (0.0 если не прочиталась)."""
    dz = get_param(m, "RC2_DZ")
    if dz is None or dz <= 0:
        return 0.0
    print("мёртвая зона тангажа RC2_DZ: %.0f мкс" % dz)
    return float(dz)


def num(v, fmt="%.1f"):
    return "" if v is None else fmt % v


def read_channels(msg, count=8):
    return [getattr(msg, "chan%d_raw" % i, 0) for i in range(1, count + 1)]


def scan(m, count):
    """Показать живые каналы пульта. Ничего не шлёт в аппарат."""
    print("Двигайте ручки и щёлкайте тумблеры. Ctrl-C — выход.")
    lo = [None] * count
    hi = [None] * count
    t_last = 0.0
    while True:
        msg = m.recv_match(type="RC_CHANNELS", blocking=True, timeout=3)
        if msg is None:
            print(
                "RC_CHANNELS не приходит: приёмник не подключён, пульт "
                "выключен или SERIALx_PROTOCOL не 23 (RCIN)"
            )
            continue
        ch = read_channels(msg, count)
        for i, v in enumerate(ch):
            lo[i] = v if lo[i] is None else min(lo[i], v)
            hi[i] = v if hi[i] is None else max(hi[i], v)
        if time.time() - t_last < 0.5:
            continue
        t_last = time.time()
        moved = [str(i + 1) for i in range(count) if hi[i] - lo[i] > 100]
        print(
            "  "
            + "  ".join("%d:%4d" % (i + 1, v) for i, v in enumerate(ch))
            + "   шевелились: "
            + (",".join(moved) or "—")
        )


def main(a):
    warn_if_bridge()
    m = connect()

    if a.scan:
        request_stream(m, RC_CHANNELS, 50000)
        try:
            scan(m, a.scan_channels)
        except KeyboardInterrupt:
            print("")
        return

    for msg_id, us in (
        (RC_CHANNELS, 20000),
        (HEARTBEAT, 250000),
        (ATTITUDE, 50000),
        (LOCAL_POSITION_NED, 50000),
        (SCALED_PRESSURE, 100000),
        (SYS_STATUS, 200000),
        (SERVO_OUTPUT_RAW, 100000),
        (DISTANCE_SENSOR, 100000),
    ):
        request_stream(m, msg_id, us)

    preflight(m, a)
    a.max_angle = angle_limit(m, a)
    dz_thr = throttle_dz_us(m) if a.do == "shelf" else 0.0
    dz_pitch = 0.0
    dz_roll = 0.0
    pitch_back_sign = 1
    if a.do == "shelf" and (
        getattr(a, "dist_target", 0.0) > 0.0
        or int(getattr(a, "shelf_sections", 1) or 1) > 1
        or getattr(a, "aruco_file", "")
    ):
        dz_pitch = pitch_dz_us(m)
        rc1_dz = get_param(m, "RC1_DZ")
        dz_roll = float(rc1_dz) if rc1_dz is not None else 0.0
        sign_arg = int(getattr(a, "dist_pitch_sign", 0) or 0)
        if sign_arg in (-1, 1):
            pitch_back_sign = sign_arg
        else:
            rc2_rev = get_param(m, "RC2_REVERSED")
            pitch_back_sign = -1 if (rc2_rev is not None and int(round(rc2_rev)) == 1) else 1
        if getattr(a, "dist_target", 0.0) > 0.0:
            print(
                "дальномер TF-Luna: цель %.2f м, защита <%.2f м, знак pitch назад=%+d"
                % (a.dist_target, getattr(a, "dist_min", 1.0), pitch_back_sign)
            )
    sup = Supervisor(
        a,
        hover_throttle(m, a.hover_thr),
        dz=(dz_pitch, dz_thr, dz_roll),
        pitch_back_sign=pitch_back_sign,
    )
    deadline(a, sup)
    echo = EchoWatch(a.echo_window)
    operator = OperatorCommands()
    operator_pending = None

    os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
    log = open(a.log, "w", encoding="utf-8")
    log.write(
        "t_s,t_unix,kto,blok,rezhim,sw,go,rc_age,rc_ok,echo,thr_in,"
        "ovr_roll,ovr_pitch,ovr_thr,ovr_yaw,"
        "roll_deg,pitch_deg,tilt_deg,rate_dps,alt,volts,"
        "out1,out2,out3,out4,faza,"
        "yaw_deg,armed,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,dist_front_m\n"
    )
    durable_flush(log)
    sync_parent(a.log)

    st = {
        "sw": None,
        "go": None,
        "mode": None,
        "roll_in": None,
        "pitch_in": None,
        "yaw_in": None,
        "thr_in": None,
        "tilt": None,
        "rate": None,
        "volts": None,
        "rc_age": None,
        "att_age": None,
        "rc": [""] * 8,
        "rc_health": None,
        "echo": None,
        "armed": False,
        "pitch_deg": None,
        "yaw_deg": None,
        "alt": None,
        "dist_front": None,
        "dist_down": None,
        "ned_x": None,
        "ned_y": None,
        "outs": (0, 0, 0, 0),
    }
    roll_deg = pitch_deg = 0.0
    yaw_deg = None
    alt = None
    dist_front = None
    dist_left = None
    dist_right = None
    dist_down = None
    ned_x = ned_y = None
    p0 = None
    outs = (0, 0, 0, 0)
    t_rc = t_att = t_baro = t_dist_front = t_dist_left = t_dist_right = t_dist_down = t_ned = None
    t0 = time.time()
    t_send = 0.0
    t_rel = 0.0
    t_flush = 0.0
    t_sync = t0
    t_gave = t0

    print("тумблер: канал %d, взять >%d, отдать <%d мкс." % (a.sw_ch, a.sw_hi, a.sw_lo))
    if a.go_ch > 0:
        wait = ("%.0f с" % a.go_wait) if a.go_wait > 0 else "без срока"
        print(
            "упражнение: канал %d, начать >%d, отменить <%d мкс; ждём щелчок %s"
            % (a.go_ch, a.go_hi, a.go_lo, wait)
        )
    else:
        print("⚠️ второго тумблера нет (--go-ch 0): упражнение начнётся сразу")
    print(
        "упражнение: %s, отклонение %d мкс. Управление у пилота. Ctrl-C — выход."
        % (a.do, a.deflect)
    )
    try:
        while a.run_sec <= 0 or time.time() - t0 < a.run_sec:
            msg = m.recv_match(
                type=[
                    "RC_CHANNELS",
                    "ATTITUDE",
                    "LOCAL_POSITION_NED",
                    "SCALED_PRESSURE",
                    "SYS_STATUS",
                    "SERVO_OUTPUT_RAW",
                    "HEARTBEAT",
                    "DISTANCE_SENSOR",
                ],
                blocking=True,
                timeout=0.2,
            )
            now = time.time()
            if msg is not None:
                kind = msg.get_type()
                if kind == "RC_CHANNELS":
                    st["rc"] = read_channels(msg, 8)
                    st["sw"] = getattr(msg, "chan%d_raw" % a.sw_ch, None)
                    if a.go_ch > 0:
                        st["go"] = getattr(msg, "chan%d_raw" % a.go_ch, None)
                    if sup.pi_rules:
                        echo.saw(
                            now,
                            (
                                msg.chan1_raw,
                                msg.chan2_raw,
                                msg.chan3_raw,
                                msg.chan4_raw,
                            ),
                        )
                        st["echo"] = echo.status()
                    else:
                        st["roll_in"] = msg.chan1_raw
                        st["pitch_in"] = msg.chan2_raw
                        st["thr_in"] = msg.chan3_raw
                        st["yaw_in"] = msg.chan4_raw
                    t_rc = now
                elif kind == "ATTITUDE":
                    roll_deg = math.degrees(msg.roll)
                    pitch_deg = math.degrees(msg.pitch)
                    yaw_deg = math.degrees(msg.yaw)
                    st["tilt"] = tilt_deg(msg.roll, msg.pitch)
                    st["rate"] = math.degrees(
                        max(abs(msg.rollspeed), abs(msg.pitchspeed), abs(msg.yawspeed))
                    )
                    t_att = now
                elif kind == "SCALED_PRESSURE":
                    if p0 is None:
                        p0 = msg.press_abs
                    alt = 44330.0 * (1.0 - (msg.press_abs / p0) ** 0.1903)
                    t_baro = now
                elif kind == "SYS_STATUS":
                    st["volts"] = msg.voltage_battery / 1000.0
                    if msg.onboard_control_sensors_present & RC_RECEIVER_BIT:
                        st["rc_health"] = bool(
                            msg.onboard_control_sensors_health & RC_RECEIVER_BIT
                        )
                elif kind == "SERVO_OUTPUT_RAW":
                    outs = (
                        msg.servo1_raw,
                        msg.servo2_raw,
                        msg.servo3_raw,
                        msg.servo4_raw,
                    )
                elif kind == "HEARTBEAT":
                    st["mode"] = msg.custom_mode
                    st["armed"] = bool(msg.base_mode & 128)
                elif kind == "LOCAL_POSITION_NED":
                    ned_x = float(msg.x)
                    ned_y = float(msg.y)
                    t_ned = now
                elif kind == "DISTANCE_SENSOR":
                    orient = getattr(msg, "orientation", None)
                    cur_cm = getattr(msg, "current_distance", 0)
                    dmin_cm = getattr(msg, "min_distance", 0)
                    dmax_cm = getattr(msg, "max_distance", 0)
                    qual = getattr(msg, "signal_quality", 0)
                    # В MAVLink signal_quality == 1 означает невалидное/вне диапазона измерение.
                    valid_rng = (
                        cur_cm > 0
                        and qual != 1
                        and (dmin_cm == 0 or cur_cm >= dmin_cm)
                        and (dmax_cm == 0 or cur_cm <= dmax_cm)
                    )
                    if valid_rng and orient == DIST_ORIENT_FORWARD:
                        dist_front = cur_cm / 100.0
                        t_dist_front = now
                    elif valid_rng and orient == DIST_ORIENT_LEFT:
                        dist_left = cur_cm / 100.0
                        t_dist_left = now
                    elif valid_rng and orient == DIST_ORIENT_RIGHT:
                        dist_right = cur_cm / 100.0
                        t_dist_right = now
                    elif valid_rng and orient == DIST_ORIENT_DOWN:
                        dist_down = cur_cm / 100.0
                        t_dist_down = now

            st["rc_age"] = None if t_rc is None else now - t_rc
            st["att_age"] = None if t_att is None else now - t_att
            baro_age = None if t_baro is None else now - t_baro
            alt_fresh = alt if (baro_age is not None and baro_age <= a.tel_timeout) else None
            dist_age = None if t_dist_front is None else now - t_dist_front
            dist_front_fresh = (
                dist_front if (dist_age is not None and dist_age <= a.tel_timeout) else None
            )
            left_age = None if t_dist_left is None else now - t_dist_left
            dist_left_fresh = (
                dist_left if (left_age is not None and left_age <= a.tel_timeout) else None
            )
            right_age = None if t_dist_right is None else now - t_dist_right
            dist_right_fresh = (
                dist_right if (right_age is not None and right_age <= a.tel_timeout) else None
            )
            down_age = None if t_dist_down is None else now - t_dist_down
            dist_down_fresh = (
                dist_down if (down_age is not None and down_age <= a.tel_timeout) else None
            )
            ned_age = None if t_ned is None else now - t_ned
            ned_ok = ned_age is not None and ned_age <= a.tel_timeout
            st["pitch_deg"] = pitch_deg
            st["yaw_deg"] = yaw_deg
            st["alt"] = alt_fresh
            st["dist_front"] = dist_front_fresh
            st["dist_left"] = dist_left_fresh
            st["dist_right"] = dist_right_fresh
            st["dist_down"] = dist_down_fresh
            st["ned_x"] = ned_x if ned_ok else None
            st["ned_y"] = ned_y if ned_ok else None
            st["outs"] = outs

            request = operator.take()
            if request == 'ARM':
                sup.operator_pi = True
                sup.blocked = False
                sup.refused = ""
                arm(m, 1)
                operator_pending = 'ARM'
                print("OPERATOR ARM: команда отправлена", flush=True)
            elif request == 'DISARM':
                sup.operator_pi = False
                sup._give_back("OPERATOR DISARM: управление возвращено пилоту", True)
                release_now(m)
                m.mav.command_long_send(
                    m.target_system,
                    m.target_component,
                    MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    0,
                    FORCE_DISARM,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
                operator_pending = 'DISARM'
                print("OPERATOR DISARM: команда отправлена", flush=True)
            elif request and request.startswith("MODE:"):
                mode_num = {
                    "MODE:STABILIZED": MODE_STABILIZE,
                    "MODE:ALTITUDE": MODE_ALT_HOLD,
                    "MODE:LAND": MODE_LAND,
                }.get(request)
                if mode_num is None:
                    print(
                        "OPERATOR MODE: неподдерживаемый запрос %s" % request,
                        flush=True,
                    )
                else:
                    set_mode(m, mode_num, settle=0)
                    operator_pending = request
                    print("OPERATOR MODE: %s отправлен" % request, flush=True)
            if operator_pending == "ARM" and st["armed"]:
                print("OPERATOR ARM: подтверждён armed=1", flush=True)
                operator_pending = None
            elif operator_pending == "DISARM" and not st["armed"]:
                print("OPERATOR DISARM: подтверждён armed=0", flush=True)
                operator_pending = None
            elif operator_pending and operator_pending.startswith("MODE:"):
                expected = {
                    "MODE:STABILIZED": MODE_STABILIZE,
                    "MODE:ALTITUDE": MODE_ALT_HOLD,
                    "MODE:LAND": MODE_LAND,
                }[operator_pending]
                if st["mode"] == expected:
                    print("OPERATOR MODE: %s подтверждён" % operator_pending, flush=True)
                    operator_pending = None

            cmd, event = sup.step(now, st)

            if event:
                print("[%6.1f] %s" % (now - t0, event))
                if a.tune and (
                    event.startswith("НЕ БЕРУ") or event.startswith("СБРОС")
                ):
                    play_tune(m, TUNE_REFUSE)

            if cmd is RELEASE:
                release_now(m)
                t_send = 0.0
                t_rel = now
                t_gave = now
                cmd = None
                echo.reset()
                st["echo"] = None
                if a.tune:
                    play_tune(m, TUNE_BACK)
            elif cmd is not None and now - t_send >= 1.0 / a.hz:
                rc_override(m, cmd[2], roll=cmd[0], pitch=cmd[1], yaw=cmd[3])
                echo.sent_cmd(now, cmd, sup.base)
                t_send = now

            if (
                not sup.pi_rules
                and now - t_gave <= a.release_burst
                and now - t_rel >= 1.0 / a.release_hz
            ):
                release_now(m, tries=1)
                t_rel = now

            ovr = cmd if isinstance(cmd, tuple) else ("", "", "", "")
            log.write(
                "%.2f,%.3f,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,"
                "%.1f,%.1f,%s,%s,%s,%s,%d,%d,%d,%d,%s,%s,%s,"
                "%s,%s,%s,%s,%s,%s,%s,%s,%s\n"
                % (
                    now - t0,
                    now,
                    "pi" if sup.pi_rules else "pilot",
                    1 if sup.blocked else 0,
                    mode_name(st["mode"]),
                    st["sw"],
                    st["go"],
                    "" if st["rc_age"] is None else round(st["rc_age"], 3),
                    "" if st["rc_health"] is None else int(st["rc_health"]),
                    "" if st["echo"] is None else int(st["echo"]),
                    st["thr_in"],
                    ovr[0],
                    ovr[1],
                    ovr[2],
                    ovr[3],
                    roll_deg,
                    pitch_deg,
                    "" if st["tilt"] is None else round(st["tilt"], 1),
                    "" if st["rate"] is None else round(st["rate"], 1),
                    "" if alt_fresh is None else "%.2f" % alt_fresh,
                    "" if st["volts"] is None else round(st["volts"], 2),
                    outs[0],
                    outs[1],
                    outs[2],
                    outs[3],
                    sup.phase,
                    num(yaw_deg),
                    int(st["armed"]),
                    *st["rc"],
                    "" if dist_front_fresh is None else "%.2f" % dist_front_fresh,
                )
            )
            if now - t_flush >= 0.2:
                log.flush()
                t_flush = now
            if now - t_sync >= 1.0:
                os.fsync(log.fileno())
                t_sync = now
    except KeyboardInterrupt:
        print("\nCtrl-C")
    finally:
        # Только снять подмену. НЕ разоружать: аппарат может быть в воздухе.
        rc_release(m)
        try:
            durable_flush(log)
        finally:
            log.close()
        print("подмена снята, управление у пилота. Лог: %s" % a.log)


def build_parser():
    p = argparse.ArgumentParser()
    p.add_argument(
        "--scan",
        action="store_true",
        help="показать каналы пульта и выйти (ничего не шлёт)",
    )
    p.add_argument("--scan-channels", type=int, default=8)
    p.add_argument(
        "--sw-ch",
        type=int,
        default=6,
        help="канал тумблера передачи управления (CH6 / SF = крайний правый)",
    )
    p.add_argument("--sw-hi", type=int, default=1700, help="выше этого Pi берёт управление")
    p.add_argument(
        "--sw-lo", type=int, default=1600, help="ниже этого Pi отдаёт управление (гистерезис)"
    )
    p.add_argument(
        "--take-mode",
        default="alt_hold",
        choices=["alt_hold", "loiter", "alt_or_loiter", "any"],
        help="в каких режимах Pi имеет право взять управление "
        "(alt_hold — полёт, loiter / alt_or_loiter — GPS-denied с MTF-01, any — стенд)",
    )
    p.add_argument(
        "--go-ch",
        type=int,
        default=0,
        help="опциональный канал тумблера «выполняй»; 0 = не используется (упражнение идёт сразу по CH6)",
    )
    p.add_argument("--go-hi", type=int, default=1700, help="выше этого упражнение начинается")
    p.add_argument("--go-lo", type=int, default=1600, help="ниже этого упражнение отменяется")
    p.add_argument(
        "--go-wait",
        type=float,
        default=0.0,
        help="необязательный предел ожидания щелчка «выполняй», с; 0 = без срока",
    )
    p.add_argument(
        "--do",
        default="level",
        choices=["level", "pitch", "roll", "doublet", "sine", "climb", "motors", "shelf"],
        help="упражнение: level — ровно; climb — вертикаль (ALT_HOLD); "
        "shelf — автономное сканирование стеллажа (ALT_HOLD, все 4 канала); "
        "motors — ⚠️ СТЕНД, ВИНТЫ СНЯТЫ",
    )
    p.add_argument("--axis", default="pitch", choices=["pitch", "roll"], help="ось для doublet/sine")
    p.add_argument("--sine-hz", type=float, default=0.5, help="частота синусоиды, Гц")
    p.add_argument("--cycles", type=float, default=3, help="сколько периодов синусоиды")
    p.add_argument("--deflect", type=int, default=60, help="отклонение стика в упражнении, мкс")
    p.add_argument(
        "--deflect-thr",
        type=int,
        default=0,
        help="отклонение стика газа для climb, мкс; 0 = как --deflect",
    )
    p.add_argument("--settle", type=float, default=3.0, help="пауза ровно, с")
    p.add_argument("--hold", type=float, default=2.0, help="удержание отклонения, с")
    p.add_argument(
        "--hover-thr",
        type=int,
        default=0,
        help="газ висения в мкс; 0 = взять середину RC3_MIN..RC3_MAX",
    )
    p.add_argument(
        "--max-sec",
        type=float,
        default=0.0,
        help="необязательный предел одного владения, с; 0 = до CH6 вниз; -1 = план + grace",
    )
    p.add_argument("--grace", type=float, default=5.0, help="запас к длине упражнения, с")
    p.add_argument(
        "--max-angle",
        type=float,
        default=0.0,
        help="порог по наклону, °; 0 = взять ATC_ANGLE_MAX / ANGLE_MAX с борта",
    )
    p.add_argument(
        "--echo-window",
        type=float,
        default=1.0,
        help="сколько ждать подтверждения подмены в RC_CHANNELS, с",
    )
    p.add_argument("--tune", action="store_true", help="пищать полётником при отказе/сбросе")
    p.add_argument("--max-rate", type=float, default=400.0, help="порог по угловой скорости, °/с")
    p.add_argument(
        "--min-volt", type=float, default=21.0, help="порог по напряжению (6S: 21.0 В)"
    )
    p.add_argument("--rc-timeout", type=float, default=0.5, help="таймаут RC_CHANNELS, с")
    p.add_argument("--tel-timeout", type=float, default=1.0, help="таймаут ATTITUDE, с")
    p.add_argument("--hz", type=float, default=20.0, help="темп подмены стиков, Гц")
    p.add_argument(
        "--release-hz", type=float, default=5.0, help="темп кадров «отпустить» в пачке, Гц"
    )
    p.add_argument(
        "--release-burst",
        type=float,
        default=1.0,
        help="длительность пачки кадров «отпустить» после возврата, с",
    )
    p.add_argument(
        "--max-override-time",
        type=float,
        default=3.0,
        help="предел разумного для RC_OVERRIDE_TIME, с",
    )
    p.add_argument(
        "--allow-no-timeout",
        action="store_true",
        help="работать без RC_OVERRIDE_TIME (линия обороны остаётся одна)",
    )
    p.add_argument(
        "--allow-no-rc",
        action="store_true",
        help="разрешить управление страницей без пульта; живой пульт всегда главнее",
    )
    p.add_argument("--rc-probe", type=float, default=2.0, help="окно замера темпа RC_CHANNELS, с")
    p.add_argument(
        "--start-timeout",
        type=float,
        default=60.0,
        help="сколько ждать, пока тумблер вернут пилоту, с",
    )
    p.add_argument("--run-sec", type=float, default=0.0, help="время работы скрипта, с; 0 = без предела")
    # --- инвентаризационный режим стеллажа (--do shelf) ---
    p.add_argument(
        "--shelf-top",
        type=float,
        default=2.5,
        help="высота подъёма вдоль стеллажа от alt0, м",
    )
    p.add_argument(
        "--shelf-ceiling-margin",
        type=float,
        default=0.5,
        help="запас жёсткого потолка сверх --shelf-top, м (при достижении -> спуск)",
    )
    p.add_argument(
        "--shelf-climb-us",
        type=int,
        default=80,
        help="добавка газа вверх (сверх THR_DZ) при подъёме вдоль стеллажа, мкс",
    )
    p.add_argument(
        "--shelf-descend-us",
        type=int,
        default=0,
        help="уменьшение газа при спуске, мкс; 0 = shelf_climb_us * 0.95",
    )
    p.add_argument(
        "--shelf-tol",
        type=float,
        default=0.15,
        help="допуск выхода на верхнюю и нижнюю высоты стеллажа, м",
    )
    p.add_argument(
        "--shelf-top-hold",
        type=float,
        default=1.0,
        help="выдержка в верхней точке стеллажа перед спуском, с",
    )
    p.add_argument(
        "--shelf-pause-file",
        default=DEFAULT_PAUSE_FILE,
        help="файл-маркер паузы от читалки штрихкодов",
    )
    p.add_argument(
        "--shelf-pause-ttl",
        type=float,
        default=1.5,
        help="таймаут свежести маркера паузы, с",
    )
    p.add_argument(
        "--shelf-pause-max",
        type=float,
        default=5.0,
        help="максимальная длительность одной паузы по штрихкоду, с",
    )
    # --- опциональное удержание дистанции по TF-Luna и переход к соседней колонке (S2) ---
    p.add_argument(
        "--dist-target",
        type=float,
        default=0.0,
        help="целевая дистанция до стеллажа по TF-Luna, м (0 = выключено; обычно 1.5)",
    )
    p.add_argument(
        "--dist-min",
        type=float,
        default=1.0,
        help="минимально безопасная дистанция до стеллажа, м (< dist-min -> стоп набора и отход)",
    )
    p.add_argument(
        "--dist-deadband",
        type=float,
        default=0.10,
        help="мёртвая зона контроллера дистанции, м",
    )
    p.add_argument(
        "--dist-kp",
        type=float,
        default=120.0,
        help="пропорциональный коэффициент подстройки pitch по дистанции, мкс/м",
    )
    p.add_argument(
        "--dist-max-us",
        type=int,
        default=100,
        help="максимальное отклонение ch2 (pitch) при удержании дистанции, мкс",
    )
    p.add_argument(
        "--dist-retreat-us",
        type=int,
        default=120,
        help="отклонение ch2 (pitch) при срабатывании защиты < --dist-min (отход назад), мкс",
    )
    p.add_argument(
        "--dist-slew-us",
        type=int,
        default=30,
        help="ограничение скорости изменения ch2 (pitch), мкс/шаг (0 = без ограничения)",
    )
    p.add_argument(
        "--dist-gap-m",
        type=float,
        default=0.0,
        help="игнорировать просветы между полками дальше dist-target + dist-gap-m, м (0 = выключено)",
    )
    p.add_argument(
        "--dist-pitch-sign",
        type=int,
        choices=(-1, 0, 1),
        default=0,
        help="знак ch2 для отхода назад (+1 при RC2_REVERSED=0, -1 при RC2_REVERSED=1, 0 = авто)",
    )
    p.add_argument(
        "--shelf-shift-sec",
        type=float,
        default=0.0,
        help="опциональный боковой переход к соседней колонке после спуска, с (0 = выключено)",
    )
    p.add_argument(
        "--shelf-shift-us",
        type=int,
        default=0,
        help="отклонение ch1 (roll) при переходе к соседней колонке, мкс (+ вправо, - влево)",
    )
    # --- опциональный многосекционный / коридорный маршрут и посадка по ArUco ---
    p.add_argument(
        "--shelf-mode",
        choices=("snake", "corridor"),
        default="snake",
        help="тип складского маршрута: snake (вертикальная змейка) или corridor (вдоль двух стеллажей по ярусам с разворотами 180°)",
    )
    p.add_argument(
        "--corridor-length",
        type=float,
        default=4.90,
        help="длина прохода вдоль двух стеллажей для --shelf-mode corridor, м",
    )
    p.add_argument(
        "--corridor-tiers",
        default="0.0,0.50,1.00,1.50",
        help="относительные высоты ярусов сверх alt0 через запятую для --shelf-mode corridor, м",
    )
    p.add_argument(
        "--corridor-cruise-us",
        type=int,
        default=145,
        help="отклонение pitch при прямолинейном полёте вдоль коридора, мкс",
    )
    p.add_argument(
        "--corridor-yaw-max-us",
        type=int,
        default=180,
        help="макс. отклонение yaw при развороте на 180° в конце прохода, мкс",
    )
    p.add_argument(
        "--shelf-sections",
        type=int,
        default=1,
        help="число секций стеллажа в проходе (1 = стандартный проход вверх-вниз; 3 = змейка по 3 секциям)",
    )
    p.add_argument(
        "--shelf-bay-step",
        type=float,
        default=1.60,
        help="шаг горизонтального перехода между соседними секциями, м",
    )
    p.add_argument(
        "--shelf-shift-dir",
        type=int,
        choices=(-1, 1),
        default=1,
        help="направление перехода по секциям (+1 вправо по борту, -1 влево)",
    )
    p.add_argument(
        "--shelf-lat-kp",
        type=float,
        default=150.0,
        help="пропорциональный коэффициент бокового удержания/сдвига, мкс/м",
    )
    p.add_argument(
        "--shelf-shift-max-us",
        type=int,
        default=130,
        help="макс. отклонение roll при переходе между секциями, мкс",
    )
    p.add_argument(
        "--shelf-shift-tol",
        type=float,
        default=0.14,
        help="допуск выхода на ось следующей секции, м",
    )
    p.add_argument(
        "--aruco-file",
        default="",
        help="JSON-файл цели ArUco нижней камеры (пусто = без визуальной посадки)",
    )
    p.add_argument(
        "--aruco-ttl",
        type=float,
        default=0.6,
        help="таймаут свежести детекции ArUco, с",
    )
    p.add_argument(
        "--aruco-rel-fwd",
        type=float,
        default=0.0,
        help="относительная координата ArUco вперёд от точки взлёта (0.0 = на точке взлёта), м",
    )
    p.add_argument(
        "--aruco-rel-right",
        type=float,
        default=0.0,
        help="относительная координата ArUco вправо от точки взлёта, м (0.0 = возврат в точку взлёта)",
    )
    p.add_argument(
        "--aruco-transit-alt-rel",
        type=float,
        default=1.25,
        help="высота перелёта к зоне ArUco сверх alt0, м",
    )
    p.add_argument("--log", default=next_log("fpv"))
    return p


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    main(build_parser().parse_args())
