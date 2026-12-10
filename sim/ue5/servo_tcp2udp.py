#!/usr/bin/env python3
"""Windows-половина servo-релея (TCP -> локальный UDP к Cosys-AirSim ControlPort).

Пара к `sim/ue5/servo_udp2tcp.py`: гарантирует доставку servo-пакетов ArduPilot SITL
из WSL в Windows даже при активном VPN TUN, блокирующем исходящий UDP из WSL.
"""

from __future__ import annotations

import argparse
import socket
import struct
import sys
import time


def serve(tcp_port: int, udp_port: int) -> None:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", tcp_port))
    srv.listen(1)
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print(f"[servo-relay-win] tcp 0.0.0.0:{tcp_port} -> udp 127.0.0.1:{udp_port}", flush=True)

    while True:
        conn, addr = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"[servo-relay-win] peer {addr}", flush=True)
        buf = b""
        forwarded = 0
        t0 = time.monotonic()
        try:
            while True:
                chunk = conn.recv(4096)
                if not chunk:
                    break
                buf += chunk
                while len(buf) >= 2:
                    (n,) = struct.unpack(">H", buf[:2])
                    if len(buf) < 2 + n:
                        break
                    udp.sendto(buf[2 : 2 + n], ("127.0.0.1", udp_port))
                    buf = buf[2 + n :]
                    forwarded += 1
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass
        rate = forwarded / max(time.monotonic() - t0, 1e-6)
        print(f"[servo-relay-win] peer gone (forwarded={forwarded}, ~{rate:.0f}/s)", flush=True)


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--tcp-port", type=int, default=9101)
    ap.add_argument("--udp-port", type=int, default=9012)
    args = ap.parse_args()
    serve(args.tcp_port, args.udp_port)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
