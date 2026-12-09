#!/bin/sh
set -eu

case "${1:-}" in
    start)
        for policy in /sys/devices/system/cpu/cpufreq/policy*; do
            [ -f "$policy/scaling_governor" ] || continue
            name=${policy##*/}
            cp "$policy/scaling_governor" "/run/sling-hold-cpu-governor-$name"
            echo performance > "$policy/scaling_governor"
        done
        ;;
    stop)
        for saved in /run/sling-hold-cpu-governor-policy*; do
            [ -f "$saved" ] || continue
            name=${saved##*/sling-hold-cpu-governor-}
            cat "$saved" > "/sys/devices/system/cpu/cpufreq/$name/scaling_governor"
            rm -f "$saved"
        done
        ;;
    *)
        echo "usage: $0 start|stop" >&2
        exit 2
        ;;
esac
