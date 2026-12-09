#!/usr/bin/env python3
"""Скачивание .BIN логов DataFlash с полётника SoloGood F405 по MAVLink.

    python dl_log.py list
    python dl_log.py get <id> [файл.bin]
    python dl_log.py erase                 # ⚠️ стирает ВСЕ логи во флеше FC

По USB (штатный путь fc.connect) скорость не упирается в 115200 — CDC отдаёт
лог за минуты. Докачка идёт по дыркам (непрерывными пропущенными участками).
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fc  # noqa: E402

CHUNK = 90  # MAVLink LOG_DATA возит ровно 90 байт
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs", "fc")


def list_logs(m):
    m.mav.log_request_list_send(m.target_system, m.target_component, 0, 0xFFFF)
    entries, t0, last = {}, time.time(), time.time()
    while time.time() - t0 < 25:
        msg = m.recv_match(type="LOG_ENTRY", blocking=True, timeout=2)
        if msg is None:
            if entries and time.time() - last > 3:
                break
            continue
        last = time.time()
        if msg.num_logs == 0:
            break
        entries[msg.id] = msg.size
        if msg.id == msg.last_log_num:
            break
    return entries


def _runs(missing):
    """Список (начало, длина) непрерывных пропусков."""
    out = []
    for i in missing:
        if out and i == out[-1][0] + out[-1][1]:
            out[-1][1] += 1
        else:
            out.append([i, 1])
    return out


def get_log(m, log_id, path):
    entries = list_logs(m)
    if log_id not in entries:
        raise SystemExit("лога #%d нет; есть: %s" % (log_id, sorted(entries)))
    size = entries[log_id]
    need = (size + CHUNK - 1) // CHUNK
    print(
        "лог #%d: %d байт (%.2f МБ), %d кусков"
        % (log_id, size, size / 1048576.0, need)
    )

    data = {}
    t_start = time.time()
    for rnd in range(1, 41):
        missing = [i for i in range(need) if i not in data]
        if not missing:
            break
        for start_i, cnt in _runs(missing):
            m.mav.log_request_data_send(
                m.target_system,
                m.target_component,
                log_id,
                start_i * CHUNK,
                cnt * CHUNK,
            )
            t_last = time.time()
            got_before = len(data)
            while time.time() - t_last < 2.0:
                msg = m.recv_match(type="LOG_DATA", blocking=True, timeout=2.0)
                if msg is None:
                    break
                t_last = time.time()
                idx = msg.ofs // CHUNK
                if idx not in data:
                    data[idx] = bytes(bytearray(msg.data[: msg.count]))
                if len(data) >= start_i + cnt or len(data) >= need:
                    break
            if len(data) == got_before:
                continue
        done = len(data)
        rate = done * CHUNK / max(time.time() - t_start, 1e-3) / 1024.0
        print(
            "проход %d: %d/%d (%.1f%%), %.0f КБ/с"
            % (rnd, done, need, 100.0 * done / need, rate),
            flush=True,
        )

    blob = b"".join(data.get(i, b"\x00" * CHUNK) for i in range(need))[:size]

    # Отрезать возможный хвост предыдущей записи до первого заголовка FMT.
    head = blob.find(b"\xa3\x95\x80")
    if head > 0:
        print("⚠️ мусор перед первым заголовком: %d байт, отрезаны" % head)
        blob = blob[head:]

    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "wb") as f:
        f.write(blob)
    print("записан %s, %d байт, дырок: %d" % (path, len(blob), need - len(data)))


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "list"
    m = fc.connect()
    if cmd == "list":
        e = list_logs(m)
        print("логов: %d" % len(e))
        for i in sorted(e):
            print("  #%-3d %9d байт  %.2f МБ" % (i, e[i], e[i] / 1048576.0))
    elif cmd == "erase":
        e = list_logs(m)
        print("на борту логов: %d, %.2f МБ" % (len(e), sum(e.values()) / 1048576.0))
        m.mav.log_erase_send(m.target_system, m.target_component)
        print("послана LOG_ERASE, жду...")
        left = e
        for _ in range(12):
            time.sleep(5)
            left = list_logs(m)
            print("  осталось логов: %d" % len(left))
            if not left:
                break
        print("чип пуст" if not left else "ВНИМАНИЕ: логи ещё видны, повторить")
    elif cmd == "get":
        lid = int(sys.argv[2])
        if len(sys.argv) > 3:
            path = sys.argv[3]
        else:
            os.makedirs(LOG_DIR, exist_ok=True)
            path = os.path.join(LOG_DIR, "log_%d.bin" % lid)
        get_log(m, lid, path)
