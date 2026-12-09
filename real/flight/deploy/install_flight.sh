#!/usr/bin/env bash
# Установка полётной части inventory_drone на Orange Pi 5B (SoloGood F405, /dev/ttyS0).
#
# Использование:
#   bash real/flight/deploy/install_flight.sh [--dry-run] [--enable] [--preset level|shelf]
#
# Безопасность (AGENTS.md §5):
#   - НЕ запускает моторы, НЕ меняет параметры FC, НЕ включает автозапуск службы без --enable.
#   - Проверяет наличие /dev/ttyS0 и отсутствие активного конфликта со sling-handoff.service.
#   - В конце обязательно делает sync (урок ERR-S-001, commit=600 на Orange Pi 5B).
set -euo pipefail

say() { printf '[install-flight] %s\n' "$*"; }
warn() { printf '[install-flight] ПРЕДУПРЕЖДЕНИЕ: %s\n' "$*" >&2; }
die() { printf '[install-flight] ОШИБКА: %s\n' "$*" >&2; exit 1; }

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd -P)"
REPO_DIR="$(cd "$SCRIPT_DIR/../../.." && pwd -P)"
FC_DEV="${DRONE_FC:-/dev/ttyS0}"
DRY_RUN=0
DO_ENABLE=0
FORCE_CONF=0
PRESET="level"

usage() {
  cat <<'EOF'
Usage: install_flight.sh [options]
  --dry-run          Проверить файлы и вывести действия без изменения системы
  --enable           Включить inventory-handoff.service (systemctl enable; по умолчанию НЕ включается)
  --preset NAME      Начальный пресет handoff.conf (level | shelf), по умолчанию level
  --force-conf       Перезаписать существующий handoff.conf
  --fc-dev PATH      Устройство UART полётника (по умолчанию /dev/ttyS0)
  --repo PATH        Корень репозитория inventory_drone
  -h, --help         Показать эту справку
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) DRY_RUN=1; shift ;;
    --enable) DO_ENABLE=1; shift ;;
    --force-conf) FORCE_CONF=1; shift ;;
    --preset)
      [ $# -ge 2 ] || die "--preset требует значение (level|shelf)"
      PRESET="$2"; shift 2 ;;
    --fc-dev)
      [ $# -ge 2 ] || die "--fc-dev требует путь"
      FC_DEV="$2"; shift 2 ;;
    --repo)
      [ $# -ge 2 ] || die "--repo требует путь"
      REPO_DIR="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) die "неизвестный аргумент: $1" ;;
  esac
done

case "$PRESET" in
  level)
    CONF_LINE='HANDOFF_ARGS="--do level"'
    ;;
  shelf)
    CONF_LINE='HANDOFF_ARGS="--do shelf --shelf-top 2.5 --shelf-ceiling-margin 0.5 --shelf-climb-us 80 --shelf-pause-max 5.0"'
    ;;
  *)
    die "неизвестный пресет '$PRESET' (допустимы: level, shelf)"
    ;;
esac

UNIT_SRC="$SCRIPT_DIR/inventory-handoff.service"
CONF_SRC="$SCRIPT_DIR/handoff.conf.example"
GOV_SRC="$SCRIPT_DIR/hold_cpu_governor.sh"
LOG_DIR="$REPO_DIR/real/flight/logs"
CONF_DST="$REPO_DIR/handoff.conf"
UNIT_DST="/etc/systemd/system/inventory-handoff.service"
GOV_DST="/usr/local/bin/hold_cpu_governor.sh"

for f in "$UNIT_SRC" "$CONF_SRC" "$GOV_SRC"; do
  [ -f "$f" ] || die "не найден файл деплоя: $f"
done

# Проверка конфликтов в юните: только sling-handoff, совместим с barcode-reader.service (Э4).
grep -q '^Conflicts=.*sling-handoff\.service' "$UNIT_SRC" \
  || die "$UNIT_SRC должен содержать Conflicts=sling-handoff.service"
if grep -q '^Conflicts=.*barcode-reader\.service' "$UNIT_SRC"; then
  die "$UNIT_SRC не должен конфликтовать с barcode-reader.service (режим Э4)"
fi

# Проверка наличия UART полётника /dev/ttyS0.
if [ -e "$FC_DEV" ]; then
  say "UART полётника найден: $FC_DEV"
else
  if [ "$DRY_RUN" -eq 1 ]; then
    warn "UART $FC_DEV отсутствует (в --dry-run продолжаем)"
  else
    die "UART $FC_DEV не найден (проверьте overlays=uart0-m2 в /boot/orangepiEnv.txt)"
  fi
fi

# Проверка активного конфликта со sling-handoff.service.
if command -v systemctl >/dev/null 2>&1; then
  if systemctl is-active --quiet sling-handoff.service 2>/dev/null; then
    if [ "$DO_ENABLE" -eq 1 ]; then
      die "sling-handoff.service активна! Сначала остановите её при снятых винтах / обесточенном FC"
    else
      warn "sling-handoff.service активна — одновременно с inventory-handoff.service запускать нельзя"
    fi
  else
    say "конфликт со sling-handoff.service не обнаружен (служба не активна)"
  fi
fi

run_cmd() {
  if [ "$DRY_RUN" -eq 1 ]; then
    say "[dry-run] $*"
  else
    "$@"
  fi
}

say "создаю каталог логов: $LOG_DIR"
run_cmd mkdir -p "$LOG_DIR"

say "устанавливаю юнит: $UNIT_DST"
run_cmd sudo install -m 0644 "$UNIT_SRC" "$UNIT_DST"

say "устанавливаю скрипт CPU governor: $GOV_DST"
run_cmd sudo install -m 0755 "$GOV_SRC" "$GOV_DST"

if [ ! -f "$CONF_DST" ] || [ "$FORCE_CONF" -eq 1 ]; then
  say "записываю $CONF_DST (пресет: $PRESET)"
  if [ "$DRY_RUN" -eq 1 ]; then
    say "[dry-run] записать $CONF_LINE в $CONF_DST"
  else
    cp "$CONF_SRC" "$CONF_DST"
    printf '\n# Установлено install_flight.sh (%s)\n%s\n' "$PRESET" "$CONF_LINE" >> "$CONF_DST"
  fi
else
  say "$CONF_DST уже существует — оставляю без изменений (перезаписать: --force-conf)"
fi

say "перечитываю конфигурацию systemd"
run_cmd sudo systemctl daemon-reload

if [ "$DO_ENABLE" -eq 1 ]; then
  say "включаю автозапуск inventory-handoff.service (--enable)"
  run_cmd sudo systemctl enable inventory-handoff.service
else
  say "автозапуск НЕ включён (передайте --enable для systemctl enable; запуск вручную: sudo systemctl start inventory-handoff)"
fi

# Обязательный sync на Orange Pi 5B (commit=600, урок ERR-S-001).
say "синхронизация ФС (commit=600, ERR-S-001)"
if [ "$DRY_RUN" -eq 1 ]; then
  say "[dry-run] sync && sudo sync"
else
  sync
  sudo sync
fi

say "готово (моторы и FC не трогали)."
