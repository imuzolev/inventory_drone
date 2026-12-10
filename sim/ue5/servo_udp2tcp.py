#!/usr/bin/env python3
"""WSL-половина servo-релея (локальный UDP от ArduCopter SITL -> TCP на Windows).

Пара к `sim/ue5/servo_tcp2udp.py`. Кадрирует UDP-датаграммы 2-байтовым префиксом длины.
"""

from __future__ import annotations

import argparse
import socket
import struct
import subprocess
import sys
import time


def windows_host_ip() -> str:
    out = subprocess.check_output(["ip", "route", "show", "default"], text=True)
    return out.split("via")[1].split()[0]


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--udp-port", type=int, default=9012)
    ap.add_argument("--tcp-port", type=int, default=9101)
    ap.add_argument("--win-host", default="")
    args = ap.parse_args()

    gw = args.win_host or windows_host_ip()
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(("127.0.0.1", args.udp_port))
    udp.settimeout(1.0)
    print(f"[servo-relay-wsl] udp 127.0.0.1:{args.udp_port} -> tcp {gw}:{args.tcp_port}", flush=True)

    tcp: socket.socket | None = None
    sent = 0
    dropped = 0
    last_report = time.monotonic()
    while True:
        if tcp is None:
            try:
                tcp = socket.create_connection((gw, args.tcp_port), timeout=3)
                tcp.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                print(
                    f"[servo-relay-wsl] tcp connected (sent={sent} dropped={dropped})",
                    flush=True,
                )
            except OSError:
                tcp = None
        try:
            data, _ = udp.recvfrom(2048)
        except TimeoutError:
            continue
        if tcp is None:
            dropped += 1
            continue
        try:
            tcp.sendall(struct.pack(">H", len(data)) + data)
            sent += 1
        except OSError:
            print("[servo-relay-wsl] tcp lost, reconnecting...", flush=True)
            try:
                tcp.close()
            except OSError:
                pass
            tcp = None
            dropped += 1
        if time.monotonic() - last_report > 30:
            last_report = time.monotonic()
            print(f"[servo-relay-wsl] sent={sent} dropped={dropped}", flush=True)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
