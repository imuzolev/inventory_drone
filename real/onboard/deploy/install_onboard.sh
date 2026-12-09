#!/usr/bin/env bash
# Установка читалки Э0.3 на борту из пакета deploy.py. Запускается на Orange Pi из
# распакованного пакета: bash <root>/bundle/onboard/deploy/install_onboard.sh <root> <log_dir>
#
# Офлайн: колёса лежат в пакете, ставятся строго по хешам wheels.lock. Без sudo.
# Не трогает: sling-handoff, камеру, полётник, SLING-овский perehvat/.venv; службу
# barcode-reader не ставит и не включает (запуск — вручную, PLAN_E0_3.md п. 9).
# Порядок: проверки → новый venv (.venv.new) → пробный прогон нового кода в новом venv →
# только потом подмена onboard/ и .venv/ вместе (прежние — onboard.prev, .venv.prev).
# Упало до подмены — рабочая пара onboard/ + .venv/ осталась как была.
set -euo pipefail

say() { printf '[install] %s\n' "$*"; }
die() { printf '[install] ОШИБКА: %s\n' "$*" >&2; exit 1; }

[ $# -eq 2 ] || die "usage: install_onboard.sh <root> <log_dir>"
ROOT="$(realpath -m "$1")"
LOG_DIR="$(realpath -m "$2")"
HOME_REAL="$(realpath -m "$HOME")"
BUNDLE="$(cd "$(dirname "$0")/../.." && pwd -P)"

# Только внутри домашней папки и не в SLING — по настоящему пути (симлинки раскрыты).
for p in "$ROOT" "$LOG_DIR"; do
  case "$p" in
    "$HOME_REAL"/perehvat|"$HOME_REAL"/perehvat/*) die "$p — это SLING, туда не ставим" ;;
    "$HOME_REAL"/?*) ;;
    *) die "$p не внутри $HOME_REAL — ставим только в домашнюю папку" ;;
  esac
done
[ "$BUNDLE" = "$ROOT/bundle" ] || die "пакет распакован в $BUNDLE, ждём $ROOT/bundle"

say "пакет: $(tr '\n' ' ' < "$BUNDLE/BUNDLE.txt")"
(cd "$BUNDLE" && sha256sum --quiet --strict -c SHA256SUMS) || die "SHA256SUMS не сошлись — пакет битый, заливать заново"
# Лишних файлов (не из SHA256SUMS) в пакете быть не должно.
extra="$(cd "$BUNDLE" && comm -13 <(cut -c67- SHA256SUMS | sort) <(find . -type f ! -name SHA256SUMS -printf '%P\n' | sort))"
[ -z "$extra" ] || die "в пакете файлы не из SHA256SUMS: $extra"

py_want="$(awk '$1 == "python" {print $2}' "$BUNDLE/BUNDLE.txt")"
py_have="$(python3 -c 'import sys; print(f"{sys.version_info[0]}.{sys.version_info[1]}")')"
[ -n "$py_want" ] || die "в BUNDLE.txt нет строки python"
[ "$py_have" = "$py_want" ] || die "python3 на борту $py_have, колёса собраны под $py_want"

# Читалка, запущенная из onboard/, не должна потерять файлы и venv из-под себя.
rc=0
pgrep -u "$(id -u)" -f 'barcode_reader\.py' >/dev/null || rc=$?
case "$rc" in
  0) die "читалка сейчас работает (pgrep barcode_reader.py) — остановите её и повторите" ;;
  1) ;;
  *) die "pgrep не смог проверить процессы (код $rc)" ;;
esac

NEW_VENV="$ROOT/.venv.new"
say "venv: собираю $NEW_VENV (без ensurepip и без сети — pip и колёса из пакета, по хешам)"
rm -rf "$NEW_VENV"
python3 -m venv --without-pip "$NEW_VENV"
pip_whl=("$BUNDLE"/wheels/pip-*.whl)
if [ "${#pip_whl[@]}" -ne 1 ] || [ ! -f "${pip_whl[0]}" ]; then
  die "в пакете нет ровно одного колеса pip"
fi
"$NEW_VENV/bin/python" "${pip_whl[0]}/pip" install --quiet --disable-pip-version-check --no-index \
  --find-links "$BUNDLE/wheels" --require-hashes -r "$BUNDLE/onboard/deploy/wheels.lock"
"$NEW_VENV/bin/python" -c 'import cv2, numpy, yaml, zxingcpp
from importlib.metadata import version as v
print("[install] импорт ок:", *(f"{p} {v(p)}" for p in ("zxing-cpp", "opencv-python-headless", "numpy", "PyYAML")))'

say "пробный прогон нового кода в новом venv по кадрам из пакета"
smoke_logs="$(mktemp -d "${TMPDIR:-/tmp}/barcode_smoke.XXXXXX")"
(cd "$BUNDLE/onboard" && "$NEW_VENV/bin/python" barcode_reader.py --config barcode_reader.yaml \
  --source images --input "$BUNDLE/smoke" --log-dir "$smoke_logs") \
  || die "читалка упала на пробных кадрах — журнал: $smoke_logs; onboard/ и .venv/ не тронуты"
"$NEW_VENV/bin/python" "$BUNDLE/onboard/deploy/smoke_check.py" "$smoke_logs" "$BUNDLE/smoke/expected.csv" \
  || die "пробный прогон не прочитал ожидаемое — журнал: $smoke_logs; onboard/ и .venv/ не тронуты"

say "подменяю onboard/ и .venv/ (прежние — onboard.prev, .venv.prev)"
rm -rf "$ROOT/onboard.new" "$ROOT/onboard.prev" "$ROOT/.venv.prev"
cp -a "$BUNDLE/onboard" "$ROOT/onboard.new"
[ -d "$ROOT/onboard" ] && mv "$ROOT/onboard" "$ROOT/onboard.prev"
[ -d "$ROOT/.venv" ] && mv "$ROOT/.venv" "$ROOT/.venv.prev"
# venv переносим целиком: bin/python — ссылка на системный python3, пути site-packages
# считаются от него; скрипты bin/pip с путём .venv.new не используем (только python -m).
mv "$NEW_VENV" "$ROOT/.venv"
mv "$ROOT/onboard.new" "$ROOT/onboard"
"$ROOT/.venv/bin/python" -c 'import cv2, zxingcpp' || die "venv после переноса не импортирует cv2/zxingcpp"
mkdir -p "$LOG_DIR"
rm -rf "$smoke_logs"
# На Orange Pi 5B корень смонтирован с commit=600 (урок ERR-S-001): сбрасываем буферы на eMMC.
sync

say "готово: $ROOT/onboard, venv $ROOT/.venv, журналы $LOG_DIR"
say "sling-handoff: $(systemctl is-active sling-handoff 2>/dev/null || true) — не трогали"
say "запуск с камерой — только по PLAN_E0_3.md п. 9 (sling-handoff остановлен с отмашки)"
