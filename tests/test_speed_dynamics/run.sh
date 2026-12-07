#!/bin/sh
set -eu
here=$(CDPATH= cd -P "$(dirname "$0")" && pwd)
lib=${LIBECU_DIR:-"$here/../../libecu"}
port=${DYNAMICS_PORT:-STM32F410}
case "$port" in
    STM32F410|STM32G431) ;;
    *) echo "DYNAMICS_PORT must be STM32F410 or STM32G431" >&2; exit 2;;
esac
case "${NUMERIC_PROFILE:-float}" in
    float) numeric=;;
    fixed) numeric=-DECU_FIXED_NUMERIC;;
    *) echo "NUMERIC_PROFILE must be float or fixed" >&2; exit 2;;
esac
usage() {
    echo "Usage: $0 [trace.csv [Kp Ki]] | --hall-load | --step-down RPS/s [trace.csv]" >&2
    echo "       $0 --current-pi [peak-load-Nm [d_kp d_ki q_kp q_ki]]" >&2
    exit 2
}
if [ "${1:-}" = --current-pi ]; then
    case $# in 1|2|6) ;; *) usage ;; esac
elif [ "${1:-}" = --hall-load ]; then
    [ "$#" -eq 1 ] || usage
elif [ "${1:-}" = --step-down ]; then
    case $# in 2|3) ;; *) usage ;; esac
else
    case $# in 0|1|3) ;; *) usage ;; esac
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/speed-dynamics.XXXXXX")
trap 'rm -rf "$tmp"' 0
trap 'exit 1' HUP INT TERM
export LC_ALL=C
"${CXX:-c++}" -std=c++17 -O2 -Wall -Wextra -Werror -fno-exceptions -fno-rtti \
    -fsanitize=undefined -fno-sanitize-recover=all -DMOTOR_1 -DLIBECU_PLL_DIAGNOSTICS=1 $numeric \
    ${SPEED_PI_HZ:+"-DLIBECU_SPEED_PI_HZ=$SPEED_PI_HZ"} \
    -I"$here/../../$port/Core/Inc" -I"$lib/include" "$here/main.cpp" "$lib/src/bldc_controller.cpp" \
    "$lib/src/foc_algorithm.cpp" "$lib/src/six_step_algorithm.cpp" "$lib/src/motor_pll.cpp" \
    "$lib/src/hall_monitor.cpp" -o "$tmp/sim"
if [ "${1:-}" = --current-pi ] || [ "${1:-}" = --hall-load ]; then
    "$tmp/sim" "$@"
    exit
fi
if [ "${1:-}" = --step-down ]; then
    trace=${3:-$tmp/trace.csv}
    "$tmp/sim" --step-down "$2" "$trace"
else
    trace=${1:-$tmp/trace.csv}
    if [ "$#" -gt 0 ]; then shift; fi
    "$tmp/sim" "$trace" "$@"
    if [ "$#" -gt 0 ]; then
        python3 "$here/metrics.py" "$trace"
        exit
    fi
fi
python3 -E "$here/metrics.py" "$trace" --check  # Keep assertions active even with PYTHONOPTIMIZE set.
