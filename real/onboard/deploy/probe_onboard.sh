#!/usr/bin/env bash
# Осмотр борта перед заливкой (deploy.py check) — ТОЛЬКО ЧТЕНИЕ: ничего не ставит, службы не
# останавливает, камеру на захват не открывает (v4l2-ctl --list-formats-ext — только запрос форматов).
# Приходит в stdin: bash -s -- <root> <log_dir>
set -u
ROOT="${1:-$HOME/barcode}"
LOG_DIR="${2:-$HOME/barcode_logs}"
sec() { printf '\n== %s\n' "$1"; }
t() { timeout 5 "$@" 2>&1; }

sec "система"
hostname; uname -m
(. /etc/os-release && echo "$PRETTY_NAME")
ldd --version 2>&1 | head -1

sec "python"
python3 --version
python3 -c 'import venv; print("модуль venv: есть")' 2>&1

sec "часы (без сети врут — t_unix в CSV те же часы, что в fpv_*.csv)"
date -u '+%F %T UTC'
echo "NTPSynchronized=$(timedatectl show -p NTPSynchronized --value 2>/dev/null || echo '?')"

sec "ресурсы"
echo "ядер: $(nproc)"
free -m | sed -n 2p
df -h "$HOME" | tail -1
for z in /sys/class/thermal/thermal_zone*/temp; do
  [ -r "$z" ] && echo "$(basename "$(dirname "$z")"): $(( $(cat "$z") / 1000 )) °C"
done

sec "sling-handoff (камера и /dev/ttyAS2 монопольные)"
echo "active:  $(systemctl is-active sling-handoff 2>/dev/null)"
echo "enabled: $(systemctl is-enabled sling-handoff 2>/dev/null)"

sec "камера"
ls -l /dev/v4l/by-id/ 2>&1
ls -l /dev/video* 2>&1
if command -v fuser >/dev/null; then
  for d in /dev/video*; do [ -e "$d" ] && t fuser -v "$d"; done
else
  echo "fuser нет"
fi
if command -v v4l2-ctl >/dev/null; then
  for d in /dev/v4l/by-id/*-video-index0; do
    [ -e "$d" ] || continue
    echo "--- $d"
    t v4l2-ctl -d "$d" --list-formats-ext | grep -E "\[[0-9]+\]|Size: Discrete (1920x1080|1280x720)" | head -20
  done
else
  echo "v4l2-ctl нет (пакет v4l-utils) — читалка выставляет v4l2_controls через него"
fi

sec "читалка"
ls -la "$ROOT" 2>&1 | head -20
if [ -x "$ROOT/.venv/bin/python" ]; then
  t "$ROOT/.venv/bin/python" -c 'from importlib.metadata import version as v
print("venv:", *(f"{p} {v(p)}" for p in ("zxing-cpp", "opencv-python-headless", "numpy", "PyYAML")))'
else
  echo "venv $ROOT/.venv: нет (поставит deploy.py push)"
fi
[ -f "$ROOT/bundle/BUNDLE.txt" ] && echo "последний пакет: $(tr '\n' ' ' < "$ROOT/bundle/BUNDLE.txt")"
pgrep -af 'barcode_reader\.py' || echo "читалка не запущена"
echo "журналы $LOG_DIR: $(ls "$LOG_DIR" 2>/dev/null | wc -l) файлов"
