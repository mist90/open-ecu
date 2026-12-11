#!/usr/bin/env bash
# Full Linux host run: g++ (C++17, ASan/UBSan), ARM GCC/binutils, Python 3.
# The ARM oracles need unicorn and pyelftools in LIBECU_TEST_ARM_PYTHON (default:
# python3). The offscreen monitor tests need PyQt6, pyqtgraph, pyserial and NumPy.
set -euo pipefail
shopt -s nullglob
if (($#)); then
    echo "Usage: $0" >&2
    exit 2
fi

unset CDPATH PYTHONOPTIMIZE LIBECU_DIR SPEED_PI_HZ DYNAMICS_PORT NUMERIC_PROFILE
unset LIBECU_OSC_BUFFER_SIZE LIBECU_FOC_DUTY_TELEMETRY TEST_BOARD_CURRENT_FILTER_HZ TEST_BOARD_DRIVE_LIMIT_A
unset LIBECU_SPEED_PI_CURRENT_CAP
export LC_ALL=C QT_QPA_PLATFORM=offscreen PYTHONDONTWRITEBYTECODE=1

tests=$(dirname -- "$(realpath -- "$0")")
root=$(dirname -- "$tests")
tmp_root=$(cd -- "${TMPDIR:-/tmp}" && pwd -P)
if [[ $tmp_root == "$tests" || $tmp_root == "$tests/"* ]]; then
    printf 'TMPDIR must be outside the tests directory: %s\n' "$tests" >&2
    exit 2
fi
work=$(mktemp -d "$tmp_root/open-ecu-tests.XXXXXX")
trap 'rm -rf -- "$work"' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# Several suites write ./test, and the PLL overwrites its CSV in place.
# Keep their relative paths to production sources without building in the checkout.
cp -R -- "$tests" "$work/tests"
for input in "$root"/*; do
    [[ $input == "$tests" ]] || ln -s -- "$input" "$work/"
done
export TMPDIR="$work" BUILD_DIR="$work"
cd -- "$work/tests"

passed=0
failures=()
run() {
    local label="$suite${1:+ / $1}" rc
    shift
    printf '\n==> %s\n' "$label"
    if (cd -- "$suite" && "$@"); then
        passed=$((passed + 1))
    else
        rc=$?
        failures+=("$label (exit $rc)")
        printf 'FAIL: %s (exit %d)\n' "$label" "$rc" >&2
    fi
}

profiles() {
    local profile
    for profile in "$@"; do run "$profile" bash ./run.sh "$profile"; done
}

arm_suite() {
    # Standalone scripts can skip these subtests. Run the available host checks
    # as well, but fail this suite if a required audit or oracle could not run.
    local missing=0
    if ! command -v arm-none-eabi-g++ >/dev/null; then
        echo "Missing arm-none-eabi-g++ for the Cortex-M checks" >&2
        missing=1
    fi
    if [[ $suite != test_profile_math ]] && ! "${LIBECU_TEST_ARM_PYTHON:-python3}" -c 'import unicorn, elftools'; then
        echo "The ARM oracle needs unicorn and pyelftools in LIBECU_TEST_ARM_PYTHON (default: python3)" >&2
        missing=1
    fi
    bash ./run.sh || return $?
    return "$missing"
}

for suite in test_*; do
    [[ -d $suite ]] || continue
    native_sources=("$suite"/*.cpp)
    if [[ -f $suite/run.sh ]] || ((${#native_sources[@]})); then
        case "$suite" in
            test_adc_scaling|test_foc|test_hall_monitor|test_open_loop) profiles float fixed ;;
            test_hall_handoff) profiles float fixed numeric-fixed ;;
            test_control)
                profiles float fixed numeric-fixed scooter-fixed board-supply
                run 'overload current cap' env LIBECU_SPEED_PI_CURRENT_CAP=1 bash ./run.sh scooter-fixed
                run 'six-step disabled' bash ./run.sh float no-six-step
                run 'open loop disabled' bash ./run.sh numeric-fixed no-open-loop
                run 'closed-loop FOC only' bash ./run.sh scooter-fixed closed-foc
                run '100 Hz, 256 OSC samples, duty telemetry off' env SPEED_PI_HZ=100 \
                    LIBECU_OSC_BUFFER_SIZE=256 LIBECU_FOC_DUTY_TELEMETRY=0 bash ./run.sh numeric-fixed
                ;;
            test_command_processor)
                run '' bash ./run.sh
                if [[ -d ../STM32F410 ]]; then profiles f410; fi
                ;;
            test_speed_dynamics)
                for port in STM32F410 STM32G431; do
                    for profile in float fixed; do
                        run "$port $profile" env DYNAMICS_PORT="$port" NUMERIC_PROFILE="$profile" bash ./run.sh
                    done
                done
                run 'MOTOR_1 load step at 1 RPS' env DYNAMICS_PORT=STM32F410 NUMERIC_PROFILE=fixed \
                    bash ./run.sh --hall-load
                ;;
            test_numeric|test_profile_math|test_voltage_limit) run 'host + ARM' arm_suite ;;
            *) run '' bash ./run.sh ;;  # Other suites own their profile matrix.
        esac
    fi
    for extra in "$suite"/run_*.sh; do
        run "${extra##*/}" bash "./${extra##*/}"
    done
    for test in "$suite"/test_*.py; do
        run "${test##*/}" python3 "./${test##*/}"
    done
done

printf '\n%d passed, %d failed\n' "$passed" "${#failures[@]}"
if ((${#failures[@]})); then
    printf '  %s\n' "${failures[@]}" >&2
    exit 1
fi
if ((passed == 0)); then echo "No automated tests found in $tests" >&2; exit 1; fi
