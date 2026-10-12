#!/usr/bin/env python3
"""servo_udp2tcp — WSL-половина servo-релея (обход мёртвого WSL→Win UDP).

Контекст (07.07.26): WFP-фильтры VPN TUN-адаптера (happ-tun) на Windows
дропают ВЕСЬ UDP из WSL наружу (Win→WSL UDP и TCP в обе стороны живут).
Servo-пакеты ArduPilot (SIM_AirSim → AirSim ControlPort) шли именно этим
направлением. Обход: ArduPilot шлёт servo на 127.0.0.1:<port> (WSL-локально,
--sim-address=127.0.0.1), эта нода ловит их и гонит по TCP на Windows-половину
(servo_tcp2udp.py), которая доставляет их AirSim локальным UDP.

Датаграммы кадрируются 2-байтовым big-endian префиксом длины. Потеря TCP —
переподключение с дропом датаграмм (servo-поток толерантен к потерям).

Usage (WSL): python3 servo_udp2tcp.py [--udp-port 9012] [--tcp-port 9101]
  Windows-адрес берётся из default route (шлюз NAT = хост).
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
    ap = argparse.ArgumentParser()
    ap.add_argument("--udp-port", type=int, default=9012)
    ap.add_argument("--tcp-port", type=int, default=9101)
    args = ap.parse_args()

    gw = windows_host_ip()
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
                print(f"[servo-relay-wsl] tcp connected (sent={sent} dropped={dropped})", flush=True)
            except OSError:
                tcp = None
        try:
            data, _ = udp.recvfrom(2048)
        except socket.timeout:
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
