#!/usr/bin/env python3
"""Виртуальный пульт ELRS для ArduCopter SITL (отправка сырых PWM на UDP --rc-in-port).

Раскладка полностью соответствует реальному пульту TX12 / EdgeTX (real/HARDWARE.md §3):
  CH1: roll     (1000..2000, центр 1500)
  CH2: pitch    (1000..2000, центр 1500)
  CH3: throttle (1000..2000, вис в ALT_HOLD/LOITER = 1500, минимум 1000)
  CH4: yaw      (1000..2000, центр 1500)
  CH5: ARM / DISARM (RC5_OPTION=153: 1900 = ARM, 1100 = DISARM)
  CH6: передача пилот <-> Pi (1100 = пилот, 1900 = Pi -> старт --do shelf)
  CH7: режимы полёта (FLTMODE_CH=7: 1100=STABILIZE, 1500=ALT_HOLD, 1700=LOITER, 1900=LAND)
  CH8: не используется (1100)

Запуск в интерактивном режиме (вместе с Gazebo GUI):
    python3 sim/bridges/virtual_rc.py --interactive
"""

from __future__ import annotations

import argparse
import signal
import socket
import struct
import sys
import threading

MODE_PWM = {
    "STABILIZE": 1100,
    "ALT_HOLD": 1500,
    "LOITER": 1700,
    "LAND": 1900,
}


class VirtualRC:
    """Фоновый передатчик 8-канального RC-потока в SITL UDP `--rc-in-port` (50 Гц)."""

    def __init__(self, host: str = "127.0.0.1", port: int = 5501, hz: float = 50.0) -> None:
        self.host = host
        self.port = port
        self.hz = hz
        self._lock = threading.Lock()
        # Безопасное исходное положение тумблеров (AGENTS.md §5):
        # CH3=1000 (газ внизу), CH5=1100 (дизарм), CH6=1100 (пилот), CH7=1100 (STABILIZE).
        self._ch = [1500, 1500, 1000, 1500, 1100, 1100, MODE_PWM["STABILIZE"], 1100]
        self._tx_enabled = True
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sock: socket.socket | None = None

    def start(self) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._thread = threading.Thread(target=self._loop, name="virtual-rc", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(2.0)
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def _loop(self) -> None:
        dt = 1.0 / max(1.0, self.hz)
        while not self._stop.is_set():
            with self._lock:
                enabled = self._tx_enabled
                pkt = struct.pack("<8H", *self._ch)
            if enabled and self._sock is not None:
                try:
                    self._sock.sendto(pkt, (self.host, self.port))
                except OSError:
                    pass
            self._stop.wait(dt)

    def snapshot(self) -> tuple[int, ...]:
        with self._lock:
            return tuple(self._ch)

    def set_channel(self, ch_num: int, pwm: int) -> None:
        pwm = max(950, min(2050, int(pwm)))
        with self._lock:
            self._ch[ch_num - 1] = pwm

    def set_sticks(
        self,
        roll: int | None = None,
        pitch: int | None = None,
        thr: int | None = None,
        yaw: int | None = None,
    ) -> None:
        with self._lock:
            if roll is not None:
                self._ch[0] = max(1000, min(2000, int(roll)))
            if pitch is not None:
                self._ch[1] = max(1000, min(2000, int(pitch)))
            if thr is not None:
                self._ch[2] = max(1000, min(2000, int(thr)))
            if yaw is not None:
                self._ch[3] = max(1000, min(2000, int(yaw)))

    def set_arm(self, armed: bool) -> None:
        self.set_channel(5, 1900 if armed else 1100)

    def set_pi_switch(self, pi_on: bool) -> None:
        self.set_channel(6, 1900 if pi_on else 1100)

    def set_mode(self, mode_name: str) -> None:
        key = mode_name.strip().upper()
        if key not in MODE_PWM:
            raise ValueError(f"Неизвестный режим {mode_name!r}; доступно: {list(MODE_PWM)}")
        self.set_channel(7, MODE_PWM[key])

    def set_tx_enabled(self, enabled: bool) -> None:
        """Включить/выключить передачу (False имитирует потерю связи RC failsafe)."""
        with self._lock:
            self._tx_enabled = bool(enabled)


def run_interactive(rc: VirtualRC) -> int:
    print(
        "=== Виртуальный пульт ELRS (SITL UDP %s:%d) ===\n"
        "Команды (ввод + Enter):\n"
        "  arm / disarm        — CH5 вверх / вниз\n"
        "  pi / pilot          — CH6 вверх (Pi) / вниз (пилот)\n"
        "  stab / alt / loit / land — CH7 режим\n"
        "  thr <1000..2000>    — стик газа CH3 (напр. thr 1500, thr 1650)\n"
        "  sticks <r> <p> <t> <y> — все 4 стика\n"
        "  s                   — показать каналы\n"
        "  q                   — выход\n"
        % (rc.host, rc.port),
        flush=True,
    )
    try:
        for line in sys.stdin:
            parts = line.strip().split()
            if not parts:
                continue
            cmd = parts[0].lower()
            if cmd in ("q", "quit", "exit"):
                break
            if cmd == "arm":
                rc.set_arm(True)
            elif cmd == "disarm":
                rc.set_sticks(thr=1000)
                rc.set_arm(False)
            elif cmd == "pi":
                rc.set_pi_switch(True)
            elif cmd == "pilot":
                rc.set_pi_switch(False)
            elif cmd in ("stab", "stabilize"):
                rc.set_mode("STABILIZE")
            elif cmd in ("alt", "alt_hold"):
                rc.set_mode("ALT_HOLD")
            elif cmd in ("loit", "loiter"):
                rc.set_mode("LOITER")
            elif cmd == "land":
                rc.set_mode("LAND")
            elif cmd == "thr" and len(parts) == 2:
                rc.set_sticks(thr=int(parts[1]))
            elif cmd == "sticks" and len(parts) == 5:
                rc.set_sticks(int(parts[1]), int(parts[2]), int(parts[3]), int(parts[4]))
            elif cmd == "s":
                pass
            else:
                print(f"неизвестная команда: {line.strip()}", flush=True)
                continue
            print("RC:", rc.snapshot(), flush=True)
    except KeyboardInterrupt:
        pass
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5501)
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--interactive", action="store_true")
    args = ap.parse_args(argv)

    rc = VirtualRC(host=args.host, port=args.port, hz=args.hz)
    rc.start()

    stop = threading.Event()

    def _on_sig(_s: int, _f: object) -> None:
        stop.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _on_sig)

    try:
        if args.interactive:
            return run_interactive(rc)
        print(f"[virtual_rc] transmitting idle RC to {args.host}:{args.port} @ {args.hz:.0f} Hz", flush=True)
        while not stop.is_set():
            stop.wait(0.5)
    finally:
        rc.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
