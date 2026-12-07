# MOTOR_1 speed and load transients on the host

From `open-ecu/`, run the production speed PI, Hall/PLL and FOC against a simulated motor.
The test needs a native C++17 compiler with UBSan and Python 3; no ARM toolchain is required.

```sh
tests/test_speed_dynamics/run.sh                                      # STM32F410, float
DYNAMICS_PORT=STM32G431 NUMERIC_PROFILE=fixed tests/test_speed_dynamics/run.sh /tmp/g431-trace.csv > /tmp/g431-metrics.csv
NUMERIC_PROFILE=fixed tests/test_speed_dynamics/run.sh --hall-load
tests/test_speed_dynamics/run.sh --step-down 1 /tmp/step-down.csv
```

`DYNAMICS_PORT` selects the STM32 port's `ecu_config.hpp`; `NUMERIC_PROFILE` selects `float` or
`fixed`. Both ports default to a 20 kHz current loop, 1 kHz speed PI and 100 Hz service. Set
`SPEED_PI_HZ=100` for the slower PI comparison. The default run exercises the production
MOTOR_1 speed PI (Kp/Ki = 46/20) and exits nonzero on a failed response budget. An optional
path keeps the 2 ms trace, including `effective_kp` and `effective_ki` read from the controller.
Trailing `Kp Ki` arguments select constant **speed** gains for an exploratory run that reports metrics.

## What is simulated

Both builds use the same virtual bridge so that changing profile does not also change the plant.
It uses the [public F410/IHM08M1 electrical scales](../../STM32F410/Core/Inc/board_config.hpp):
31.3 V bus, centre-aligned PWM timer, shunt and gain, bus divider and 2 kHz current-feedback
filter. A fixture cap of 90% duty/modulation leaves a 10% low-side window. The three quantized
PWM compares set the phase voltages; the model returns 12-bit phase-current and bus codes to
libecu's ADC conversion. It checks the PWM window, −6 to +20 A command rails, a separate 25 A
phase-current budget, valid Hall transitions and that parking clears torque.

The two-axis RL model gets pole count, phase resistance, inductance and back-EMF constant from the
[MOTOR_1 calibration](../../libecu/include/motor_config.hpp). Its own rotor angle determines
back-EMF and Hall edges; integrated phase currents determine torque. No ideal speed, angle or
requested current is fed back to the controller. The free wheel uses the
[speed-loop fixture's](../test_speed_loop/README.md) inertia and bearing drag. The 80 kg case
adds `mass × radius²` to the inertia and `0.008 × mass × g × radius` to rolling torque
(`radius = 0.760 m / 2π`). Ideal Hall placement, no slip and one ideal current sample per phase
per carrier are model assumptions. The test does not qualify either board's switching behaviour,
ADC aperture, protection timing or real wheel response.

## Scenarios and acceptance

Each mass starts at +0.13 Hall sectors from centre. The fixture runs 20 s launches to 4 RPS,
with and without a brake pulse at 10–12 s (3 A torque equivalent, about 1.11 N·m). It separately
preconditions for 140 s before a 3→4 or 5→4 RPS step, or the same brake pulse at constant 4 RPS.
The light wheel also runs ten 10 s plateaus: 0.5, 1, 2, …, 9 RPS. The trace checks
that the gains stay at the configured pair; the calibrated sweep must reach beyond
7 RPS in filtered feedback.

The trace separates model wheel speed, selected PI feedback, monitor/PLL speed and requested,
FOC-measured and torque-producing `Iq`. The [response budgets](metrics.py) use **model wheel
speed**. `t90` is the first crossing of 90% of the step; `tsettle` is the first entry into a
continuous 3 s window within ±2%. Tail metrics cover the last 3 s.

| Case | Checks on default gains |
| --- | --- |
| Launch without brake | `0.7 < t90 < 2 s` (light) or `4 < t90 < 7 s` (80 kg); settles; tail peak-to-peak <5 RPM |
| 3→4 and 5→4 RPS | `t90` <1 / <5 s and `tsettle` <3 / <14 s (light / 80 kg); tail error <4 RPM and overshoot <30 RPM |
| Free-wheel sweep | Tail peak-to-peak <6 RPM and tail error <4 RPM on **each** plateau |
| 9→4 and 9→5 RPS, light wheel | Within 0.1 RPS of 9 and PLL locked for the last second before the step; no lock loss after the step; settles and meets the sweep tail budgets |
| Brake at steady 4 RPS, light wheel | Minimum >2.5 RPS during braking, maximum <5.1 RPS in the first 2 s after release; tail peak-to-peak <5 RPM |

The pulse summaries also report recovery time from brake release to the first 3 s in-band
window. A missing crossing is left empty in the CSV.
The runner prints every scenario summary and reports each missed budget on stderr
before returning a nonzero status.

`--step-down RPS/s [trace.csv]` runs just the two downward steps after 22 s
at a 9 RPS setpoint, then checks the response for 20 s. The rising slope stays
at 2 RPS/s; the argument overrides the falling slope at the step (0 disables it).
The default 1 RPS/s falling ramp retained PLL lock in both steps on the STM32
fixture in float and fixed point. With 46/20 the standard 80 kg launch reaches
90% in 4.924 s on both profiles. Three free-wheel checks still fail on both boards:
after the brake pulse at 4 RPS the tail spans 115.84 RPM (float) or 116.15 RPM
(fixed), above the 5 RPM limit. At the 8 and 9 RPS sweep plateaus the spans are
6.73 and 7.24 RPM (float), or 6.71 and 7.02 RPM (fixed), above the 6 RPM limit.

`--hall-load` runs the production MOTOR_1 Hall feedback at a constant 1 RPS
command. The wheel starts against 1.11024 N·m; after 40 s the load is
removed for 8 s, then restored for 12 s. The test checks loaded entry, absence
of PLL loss after removal and a sustained return to 1 RPS (±2%) after each change.

## Constant current-PI comparison

```sh
tests/test_speed_dynamics/run.sh --current-pi > /tmp/current-pi.csv
# One case: peak brake torque (N·m), d Kp/Ki, q Kp/Ki. Zero peak disables the added load.
tests/test_speed_dynamics/run.sh --current-pi 1.11024 .549775 516.792 .008590234375 8.074875
```

The default sweep compares 16 fixed d/q tunings, including the configured pair. Each starts from
the same wheel position, once unloaded and once with 80 kg of reflected inertia. At each speed
(0.5–4 RPS in 0.5 RPS steps, then 5 and 6 RPS), the 3 s steady windows follow 12 s without and
with the added brake. Separate rows cover the 2 s brake pulse, 3 s release and 4 s triangular
load (zero → peak → zero). No current ripple or ADC noise is injected.

Each row counts every 20 kHz current-loop tick in its window. `pp` is max−min for physical wheel
speed, filtered feedback `Id/Iq`, or electromagnetic torque. `phase_peak_A` is the maximum absolute
plant phase current before ADC quantization. `iq_tracking_rms_A` compares filtered `Iq` with its
request. The last two columns count ticks at voltage saturation and at a nominal current-command rail.

Torque uses the plant's mean phase currents per PWM period and its **true rotor angle**:
`T = 1.5 p ψ Iq_rotor` before friction and load. `torque_ac_rms_Nm` is RMS about the window mean;
the pulse, release and triangle include commanded load response. The plant has one scalar inductance.
Separate `Ld/Lq` would also contribute `1.5 p (Ld−Lq) Id_rotor Iq_rotor`; `rotor_id_iq_pp_A2`
reports the span of that current product.

With the earlier 27.5/12 → 11/3 speed calibration and the configured q-axis gains, the
last 3 s of the free-wheel 0.5 RPS sweep spanned **0.59 RPM** in float and **0.56 RPM**
in fixed point. On the float F410 fixture at 1.5 RPS with the light wheel and a constant
1.11 N·m brake, the final 3 s spanned **162.5 RPM**.
