#!/usr/bin/env python3
"""Passivnoye chteniye linii FC<->Orange Pi 5B. Zapuskat' NA BORTU, tol'ko stdlib.

    python3 rawread.py [dev] [baud] [sekund]

Po umolchaniyu chitayet /dev/ttyS0 (Orange Pi 5B UART0 -> SoloGood F405 SERIAL4)
na 115200 bod. Otkryvayet port s O_NONBLOCK i CLOCAL (inache cat visnet na open()).

Chto smotret' v vyvode: schetchik 'fd' - signatury kadrov MAVLink2. Yesli bayty
idut, a 'fd' nol' - ne tot bod ili ne tot pad. Rovnyy nol' bayt - obryv libo
perepytannyye mestami TX/RX (sm. holdlow.py).

ASCII v ishodnike namerenno (sovmestimost' s cp1251 v Windows PowerShell/plink).
"""
import os
import sys
import time


def main():
    import termios

    dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyS0"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    secs = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0

    speeds = {
        9600: termios.B9600,
        57600: termios.B57600,
        115200: termios.B115200,
        230400: termios.B230400,
        460800: termios.B460800,
        921600: termios.B921600,
    }

    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = a[5] = speeds[baud]
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIFLUSH)

    buf = b""
    t0 = time.time()
    while time.time() - t0 < secs:
        try:
            d = os.read(fd, 4096)
        except (BlockingIOError, OSError):
            d = b""
        if d:
            buf += d
        else:
            time.sleep(0.02)
    os.close(fd)

    print("%s @ %d: %d bayt za %.0f s" % (dev, baud, len(buf), secs))
    if buf:
        print(buf[:96].hex())
        print(
            "MAVLink2 (fd): %d, MAVLink1 (fe): %d"
            % (buf.count(b"\xfd"), buf.count(b"\xfe"))
        )


if __name__ == "__main__":
    main()
