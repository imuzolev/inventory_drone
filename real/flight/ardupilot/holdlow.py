#!/usr/bin/env python3
"""Prizhat' TX Orange Pi 5B k nulyu, chtoby nayti pad na FC mul'timetrom.

    python3 holdlow.py [sekund] [dev]    # zapuskat' NA BORTU, tol'ko stdlib

Po umolchaniyu ispol'zuyet /dev/ttyS0 (Orange Pi 5B UART0 -> FC SERIAL4).
Uderzhivayet TX v nule (TIOCSBRK libo potok 0x00), chtoby na obestochennom FC
mul'timetrom po provalu napryazheniya tochno nayti pad, kuda prishyol provod.

Poryadok:
  * polyotnik OBESTOCHIT' (batareya snyata, USB vynut), Orange Pi zapitat';
  * chernyy shchup na pad GND polyotnika, krasnym po ocheredi po padam;
  * zapustit' skript i merit' sdvig napryazheniya v yego okno.

ASCII v ishodnike namerenno (sovmestimost' s cp1251 v Windows PowerShell/plink).
"""
import os
import sys
import time


def main():
    import fcntl
    import termios

    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 90.0
    dev = sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyS0"

    tiocsbrk = getattr(termios, "TIOCSBRK", 0x5427)
    tioccbrk = getattr(termios, "TIOCCBRK", 0x5428)

    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = a[5] = termios.B9600
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)

    mode = "break"
    try:
        fcntl.ioctl(fd, tiocsbrk)
    except Exception as e:
        mode = "potok 0x00"
        print("break nedostupen (%s), perehozhu na potok nulevyh bayt" % e, flush=True)

    print(
        "TX (%s) prizhat k nulyu, rezhim=%s, %.0f s -- MERYAY SEYCHAS"
        % (dev, mode, secs),
        flush=True,
    )
    t0 = time.time()
    try:
        while time.time() - t0 < secs:
            if mode == "break":
                time.sleep(0.2)
            else:
                try:
                    os.write(fd, b"\x00" * 64)
                except OSError:
                    pass
                time.sleep(0.005)
    finally:
        if mode == "break":
            try:
                fcntl.ioctl(fd, tioccbrk)
            except Exception:
                pass
        os.close(fd)
    print("otpustil", flush=True)


if __name__ == "__main__":
    main()
