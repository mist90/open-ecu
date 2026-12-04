# Porting Open ECU to another MCU and inverter

This guide describes the hardware contract of `libecu` and the issues found
during STM32G431 / STM32F410 bring-up and the October 2026 current-noise work.

## 1. Port boundary

Keep the application in `libecu/src/main.cpp` and implement a board factory in
`<platform>/Core/Src/board.cpp`:

- Implement `Board::initialize()`, `info()`, `pwm()`, `hall()`, `adc()`,
  `createConsole()`, `startCurrentLoop()`, `startControlLoop()`,
  `takeControlTick()` and `fail()`.
- Supply `createBoard()`, a monotonic `time_us()`, and nesting-safe critical
  sections which restore the previous interrupt-mask state.
- Provide `ecu_config.hpp`: `ActiveTiming`, `ActiveNumericProfile`,
  `ActivePiProfile` and a distinguishable firmware version.
- Implement the PWM, Hall and ADC interfaces under `libecu/hal/<platform>/`.

The controller defaults to supporting both open-loop field generation and
six-step commutation. A port can independently define `LIBECU_ENABLE_OPEN_LOOP`
or `LIBECU_ENABLE_SIX_STEP` to `0` in its `ecu_config.hpp`. Use the same values
in every translation unit: they change the layout of `MotorIo` and the controller.
With six-step omitted, the drive starts in FOC and the port can omit
`six_step_algorithm.cpp` from its link. With open loop omitted, closed-loop
velocity and torque still use Hall/PLL tracking and no field generator is built.

`BoardInfo` contains hardware facts: PWM/control rates, nominal and maximum
bus voltage, requested and actual dead time, positive drive-current and duty/modulation limits, the
low-side-clamped PWM choice and `current_feedback_filter_hz` for the current
sensing front end. Motor poles, electrical model and PI tuning
belong in `motor_config.hpp`, together with the per-axis FOC PI gains and rolling
integral ceiling. The maximum positive current command is the lower of the motor
limit and `BoardInfo::max_drive_current_a`. The port independently enforces its
measured-current limits. For example, the
[F410 raw-current trip](NUCLEO_F410RB_IHM08M1.md#hardware-overcurrent-protection)
parks the bridge. A port that enables `LIBECU_SPEED_PI_CURRENT_CAP` can also narrow
both PI output rails with `updateProtectionCap()` before a hard trip.

`BoardInfo::max_brake_current_a` specifies the board's braking current rating;
zero (the STM32 default) uses the ordinary drive rating. The shared main caps
either rating at the selected motor's `BLDC_MAX_CURRENT`. A controller built
directly with `MotorControlParams` can supply its qualified braking limit in
`max_brake_current` (zero uses `max_current`). PARKING is additionally capped
at 15 A, the service brake at the drive rating, and the undervoltage brake at
63.6 A. The negative traction-current rail is independent of these limits.

In FOC the d/q current PIs turn current errors into voltage requests for PWM.
The generic motor calibration permits optional d/q decoupling; `MOTOR_1`
rejects it. See the [current-loop equations](software.md#ordinary-dq-pi-strategy).

See [board.hpp](../libecu/include/board.hpp) and the
[F410 board port](../STM32F410/Core/Src/board.cpp).
Both electrical algorithms need phase current and bus voltage. The generic
`pwmInterruptHandler()` returns `false` without an ADC interface.

### Current acquisition

The controller consumes a coherent calibrated frame, independently of injected
registers, hardware oversampling or DMA. Raw getters retain one fixed configured
scale: single-conversion counts on F410, sums of two on G431.
Auxiliary readiness and source age remain the board's responsibility.

Hall and PLL share one clock: process one current frame per PWM period.
Run the carrier above SysTick and telemetry/configuration readers. The Hall IRQ
only marks a pending sample; give it equal or lower preemption priority. A
higher-priority break may stop the bridge and cancel the frame, but must not
read or change rotor or PI state. The carrier tracks in place with interrupts
enabled; lower-priority readers copy only the fields they need under a short
critical section.

Both STM32 ports call `pwmInterruptHandler()` once per 20-kHz PWM period.
STM32F410 enters from JEOC at the end of one 12-bit injected U/V/W scan;
STM32G431 reads dual injected results with hardware ×2 oversampling from
the down-counting TIM1 update callback. SysTick services their regular
auxiliary DMA scans. The port owns sample readiness, deadlines, raw-current
protection and shutdown on failure.

Current STM32 contracts are documented in
[F410 single-scan injected acquisition](../STM32F410/ADC_REGULAR.md) and
[G431 injected hardware x2](../STM32G431/ADC_REGULAR.md). Timing measurements below
retain their historical acquisition/scheduling configuration.

The STM32 HAL returned to injected acquisition in `35e6dce`; F410 software
double-scan acquisition was removed in `7e7f46c` on 2026-11-18. For a new
port, see [current frames and interrupt-state hooks](CURRENT_FRAME.md) for
callback routing, cancellation and capture, and [controller I/O](CONTROL_IO.md)
for field ownership.

### Board protection inputs

`BldcController::setDriveProtection(inhibited, service_brake, regen_allowed,
undervoltage_brake)` publishes the board's four inputs together. A hard
inhibit keeps the gates off. Service and undervoltage brake requests override
traction and use Hall-tracked FOC. The speed tick consumes the manual and board
brake contacts together. Both STM32 ports sample the physical contact in SysTick
when manual control is enabled. If regeneration is forbidden, those brakes
and PARKING coast; ordinary closed-loop traction can still apply current in
the motoring direction. A board with a DC-link current measurement can publish
it in amperes with `setBrakeBridgeCurrent()` (below −18 A reduces braking), or
publish its own threshold decision with `setBrakeBridgeLimiting()`.
Voltage thresholds, sensor calibration and hardware trips belong to the port.

By default both STM32 ports tolerate short Hall glitches in normal traction.
`BoardInfo::suspend_on_invalid_hall` selects immediate suspension on a single
invalid sector during Hall-controlled traction. Active brakes always require
a valid sector; a Hall reversal that disagrees with the PLL cuts the brake
current on that frame. Use the
[effective drive mode](CONTROL_IO.md#requested-and-effective-drive-modes) for
board checks that depend on the bridge being driven.

### Command protocol and transport

`Board::createConsole(BldcController&)` returns a statically allocated
`CommandProcessor&`; `startCurrentLoop()` accepts that same generic reference.
The default STM32 processor is `AtCommandProcessor`, with the existing CRC16
commands and telemetry. A board may select another processor without changing
`libecu/src/main.cpp` or the motor controller.

The processor keeps the byte API: `read()` returns 0..255 or -1 without waiting;
`write(const char*, size_t)` transmits the specified bytes, including NUL.
Implement transport once as a template deriving from the selected processor,
forward its controller/configuration arguments, and override only byte I/O.
The existing STM32 `UartCommandBridge` implementations default to AT. No heap,
RTTI or exceptions are needed.

The shared application calls:

| Hook | Context and contract |
|---|---|
| `onStarted()` | Once, after the controller and both loops start. Default is silent; AT emits its existing greeting. |
| `onControlTick()` | Foreground slow tick. The processor copies only the fields needed for each report under a short critical section. AT owns the motor/PLL/Hall telemetry switches. |
| `process()` | Every foreground iteration. Consume available input and poll any protocol deadlines; never wait for a complete frame. |
| `processOutput()` | Every foreground iteration. Drain deferred output; AT sends one buffered OSC sample per call. Default is silent. |
| `wantsCurrentSample()` | Current-loop ISR, after `pwmInterruptHandler()` returns `true`. Default false. |
| `captureCurrentSample(const MotorIo&)` | ISR, only on request. Read the completed native I/O via `controller.io()`; no formatting or transmission. Default no-op. |

The base stores only the controller pointer and has no parser or capture
buffer. AT owns the 12-byte samples; `LIBECU_OSC_BUFFER_SIZE` defaults to 1024
and can be defined target-wide (for example, 256 for a smaller-RAM board).
Every translation unit using the AT class must see the same value.
An inactive or full AT capture buffer stops requesting samples.

Keep all `printf` diagnostics routed away from a binary command UART, including
messages emitted by board initialization or fault reporting. The shared main
does not format or transmit protocol text. If the selected protocol owns
throttle/brake arbitration, build without `THROTTLE_BRAKE_CONTROL` and implement
that policy in its foreground tick using board callbacks.
With manual control enabled, `brakeEngaged()` supplies the brake contact and
`readManualThrottle(value)` supplies a normalized throttle sample. Return
`false` for an invalid sample: it cannot confirm throttle release. After a
protective stop the shared handler requires a valid idle sample followed by
a new opening before it requests traction.

## 2. MCU peripheral requirements

| Resource | Required capability / acceptance criterion |
|---|---|
| Motor PWM | Three synchronized center-aligned channels. Implement all `UP`, `DOWN` and `OFF` states, including per-leg high impedance for six-step operation. Existing power stages use three complementary output pairs. |
| Output polarity | Independent main/complementary polarity and explicit inactive/idle levels compatible with the gate driver. |
| Dead time | Hardware non-overlap generation, or an equivalent guarantee in the gate driver. Convert nanoseconds using the actual dead-time clock and report the programmed result. |
| Fast shutdown | Provide a hardware path from overcurrent detection to disabled gates, independent of ISR latency. F410 uses TIM1 BKIN. |
| PWM update | Buffered compare registers and a coherent three-phase commit at a known boundary. State/commutation updates must also be coherent. |
| ADC trigger | A hardware PWM-relative trigger at a programmable point in the valid current-sensing window. An internal compare channel is sufficient; it need not be routed to a pin. |
| Current ADC | At least two valid phase measurements per control frame; three measurements are preferable when their windows permit full Clarke. Quantify resolution, input settling and channel-to-channel timing. |
| Auxiliary ADC | Bus voltage, temperature and optional throttle, with explicit freshness and scaling contracts. |
| ADC completion | Interrupt/DMA completion that identifies a complete frame. A timer event starting conversion does not mean that data are ready. |
| DMA | Useful for background ADC and UART RX; prevents regular traffic from consuming the fast-loop interrupt budget. |
| Hall inputs | Three digital inputs with appropriate voltage levels and noise filtering. A timer Hall/XOR interface is preferable to unfiltered GPIO interrupts on noisy motor wiring. |
| Timebase | Select SysTick and speed PI rates in `ActiveTiming`. Call `update()` once on a `Service` tick, or `updateSpeedPi()` on `SpeedPiOnly`. Feedback, ramp and foreground service stay at 100 Hz. Preserve the HAL's time units. |
| Debug | A console and a way to measure real execution time: cycle counter, spare GPIO or a free-running timer. |
| Clock | Accurate, known timer/ADC/UART clocks and enough processing margin for the actual worst-case path. |

An FPU is useful but not required by `libecu`: the fixed profile uses integer
control kernels, including transforms and limiting. Cortex-M4 DSP instructions
accelerate some operations; software fallbacks have different costs. MCU MHz
alone is not a sufficient performance criterion.

The present targets have 128 KiB Flash and 32 KiB RAM. A 16-KiB target needs a
separate RAM budget, particularly for AT's default 1024-sample oscilloscope and
the stack. Reduce `LIBECU_OSC_BUFFER_SIZE` when appropriate; a non-AT processor
does not carry this buffer. The filter/ADC diagnostic F410 image used about 29.7 KiB including
its additional trace buffer and reserved stack; this is not the minimum size
of a production port. Check the linker map and stack-usage files.

## 3. PWM, gate polarity and startup

For a center-aligned counter, one carrier period is `2*ARR` counter clocks.
At 100 MHz, PSC=0 and ARR=2500 give 20 kHz. Check whether the peripheral's clock
differs from PCLK because of APB prescaling. The dead-time/filter clock divider
is a separate concern from the counter prescaler.

Both STM32 ports use center-aligned PWM1 with different modulation policies:

- G431 uses centered min/max SVPWM: zero voltage gives equal duties near 50%.
- F410 uses DPWMMIN: one low side is clamped, and zero voltage gives 0/0/0%.

### Driver-specific electrical levels

The IHM08M1's **L6398 HIN is active high and LIN is active low**. Its F410 port
inverts CHxN and uses HIN=0, LIN=1 for both-off. Copying G431 complementary
polarity would be incorrect. Verify `OFF`, forced-low-side, PWM, MOE-clear,
reset and fault-handler levels against the actual schematic.

Start with gates disabled, configure the timer/state preloads, and only then
allow the pins to drive the power stage. Fault handlers must actively command
off, including failures occurring before normal timer initialization.

### Dead-time findings on IHM08M1

At approximately 40.8 V, stationary tests passed with programmed dead times
of 1000, 900 and 800 ns. At 700 ns, equal 50% PWM caused **BKIN**. An earlier
31-V experiment also tripped at 500 ns. The retained setting is **1 us**.
These tests establish a trip boundary for those conditions, not a universally
valid minimum across load and temperature. BKIN identifies the protection
input event; it does not by itself identify the shape of the current spike.

### First ADC frame after enabling outputs

The diagnostic 1.2-A threshold exposed an invalid first frame immediately
after software enable/COM, including with filtering disabled. Its phase
measurements did not satisfy the expected current sum. Enable can occur
during an ADC aperture or before the analog front end has settled.

The diagnostic F410 port holds the zero vector for two full PWM periods
before starting feedback. Hardware break and the original fast overcurrent
check remain active. A new port should explicitly define when its first
frame is valid and seed digital filters from a valid frame.

## 4. ADC contract and timing

### Current hardware configurations

| Property | STM32G431 | STM32F410 |
|---|---|---|
| Current conversion | Two ADCs, simultaneous injected mode | One ADC, sequential injected scan |
| ADC clock | 42.5 MHz | 25 MHz |
| Sampling time | 6.5 ADC cycles | 15 ADC cycles |
| Injected ranks | ADC1: U, U (padding); ADC2: V, W; Vbus is regular DMA | U, V, W; Vbus is regular DMA |
| Oversampling | Hardware x2, no right shift | None; one 12-bit conversion per phase |
| Trigger | TIM1 OC4REF/TRGO2, rising near the peak | TIM1 OC4REF/TRGO, falling 1 us before the peak |
| Fast-loop entry | TIM1 period-elapsed callback, down-counting update only | JEOC after one complete three-phase scan |

On F410, each conversion takes `(15+12)/25 MHz = 1.08 us`.
The complete three-rank scan takes about **3.24 us**, plus trigger
synchronization. Relative to the counter peak, current apertures start near
**-1.00, +0.08 and +1.16 us** and last **0.60 us**. Account for the datasheet's
trigger latency as well.

On G431 the two ranks with x2 oversampling take approximately **1.79 us**.
U/V and W are still sampled at different times. The current timer-update
callback has no explicit JEOS readiness check; its execution delay must not
be treated as a portable guarantee that all JDR registers are fresh. Prefer
an explicit acquisition-complete event or a documented coherent-frame handoff.

### Low-side measurements have validity windows

Sampling must follow low-side turn-on, dead time, switching noise and
amplifier settling, and finish before the next relevant edge. IHM08M1's
UM1996 specifies `T-noise=1 us` and `T-rise=1 us`; the port additionally budgets
its 1-us timer dead time.

At 95% DPWMMIN modulation and 20 kHz, each of the two retained lower-duty
phases has at least about **8.86 us** of low-side conduction. The highest-duty
phase may have only 2.5 us and must be reconstructed. Validate every retained
aperture over angle and modulation, not just the total ADC sequence length.

Use full Clarke when all three measurements are valid; reconstruct a phase
when required by the actual window. The research firmware uses a conservative
all-three threshold of 60% duty. A production policy should derive validity
from each board's timing and the PWM frame being sampled. An unconditional
largest-duty rejection near zero adds measurement noise and can switch the
feedback discontinuously when the ADC current sum contains error.

### Scaling and calibration

Define whether a sample is one conversion, an average, or a sum of N
conversions. Set `CurrentSensorCalibration::injected_sample_sum` accordingly.

- G431 retains a sum of two conversions; its injected current and bus scaling
  include the factor of two.
- F410 uses single-conversion 12-bit counts for currents and regular auxiliaries;
  `Stm32Adc::INJECTED_SAMPLE_SUM` is permanently **1**.
- Regular temperature/throttle channels remain single-conversion values.
- Zero offsets, plausibility checks and raw-count protection thresholds must
  use the same units as the samples to which they are applied.
- Calibrate each current channel with a stationary motor and a known
  zero-current bridge state. On IHM08M1 the nominal bias is around **1.71 V**,
  not exactly Vref/2; use measured offsets.
- Keep current polarity explicit. Here positive shunt current is out of the
  phase into the low-side shunt; FOC negates it before its transforms.

### F410 single-scan acquisition

RM0401 Rev 4, chapter 11, provides no hardware oversampling accumulator.
Injected sequences are limited to **four** conversions; regular sequences
allow sixteen and support DMA. Repeated channels are explicitly supported
in a sequence (§11.3.3). Writing a sequence register during conversion resets
the current conversion, so sequence changes need a defined idle boundary.

The HAL captures one U/V/W injected scan per PWM period. `captureInjected()`
returns `void`; each JEOC publishes one complete frame for raw-current
protection and one controller update. Calibration offsets and raw protection
thresholds use single-conversion units. Vbus/NTC/pot use regular DMA.
There is no software second scan, pairing state, window fallback or
acquisition-mode build switch.

#### Historical software-double-scan measurements (removed 2026-11-18)

Earlier F410 prototypes and integrated builds optionally took two injected scans
per PWM period, with a single-scan fallback normalized to sum-of-two units.
That implementation has been deleted following the quieter single-scan bench
comparison. The evidence below is retained to describe those earlier images;
it is not a current configuration recommendation.

At standstill the historical mode produced one control frame per 50 us and two real scans
for every requested x2 frame. It reduced raw Iq standard deviation from about
**68 to 48 mA**, close to the expected sqrt(2) gain for uncorrelated noise.
Summing preserves half-LSB information; averaging two adjacent PWM frames
would instead add a full-frame history dependency and is a different design.

The additional scan moves the effective measurement time and consumes deadline
margin. In the prototype, first-order filtering plus x2 acquisition took about
**35.9 us from first JEOC entry to loop completion**, versus 29.9 us with one
scan. The x2 number includes the interval between the two IRQs; it is not pure
CPU execution time. Measured CCR writes with first-order filtering occurred
by approximately **38.6 us after the timer peak**, before the next peak at
50 us. Verify the Hall-update and other worst-case branches separately.

#### Earlier prototype timing: float versus fixed

The subsequent comparison included the zero-current noise floor described
below. Both F410 builds used 100 MHz, Release `-O2`, 20-kHz PWM, first-order
2-kHz filtering, PI gains 0.549775/516.792, software x2, and active OSC/telemetry.
Each capture contained **100000 control frames**:

| Numeric profile | Operating point | Mean window | Maximum window |
|---|---|---:|---:|
| fixed | Zero-current standstill | 36.67 us | 39.69 us |
| fixed | 0.5-RPS speed command | 36.30 us | 42.37 us |
| float | Zero-current standstill | 30.37 us | 33.01 us |
| float | 0.5-RPS speed command | 29.57 us | 35.01 us |

These are first-JEOC-entry-to-controller-completion intervals, including the
second ADC conversion gap, not pure CPU busy time. That prototype's four-rank
scan took about 4.32 us before this interval, plus synchronization/IRQ latency; account for
that when budgeting the complete trigger-to-output path. No overruns or board
faults occurred. All captured acquisition frames used two scans. At standstill
the noise-floor state held all three CCRs at zero throughout both measurements.

The fixed image was restored after the comparison:
`1.2.0-f410-idle-adc2-fixed`, BIN SHA-256
`b5106248147270aaecb477b47da5bbaf93a6c0fe8dfe5f6ea3b373bbc222d386`.

Those historical measurements describe the diagnostic tuning and full-Clarke
policy of the removed software-double-scan implementation. The main application's
optional feedback filters and noise floor retain independent defaults.

#### Historical main HAL validation (2026-10-27)

The integrated Release firmware was built and run in all four combinations
of float/fixed and software x1/x2. Each stationary, zero-current-demand capture
contained 100000 control frames, with active OSC/telemetry and runtime PI gains
0.549775/516.792. The main application's feedback filter and noise floor were
disabled:

| Numeric profile | Acquisition | Mean window | Maximum window |
|---|---|---:|---:|
| fixed | x1 | 26.65 us | 29.15 us |
| fixed | x2 | 33.58 us | 37.98 us |
| float | x1 | 21.53 us | 23.73 us |
| float | x2 | 28.45 us | 31.46 us |

All four maintained 20 kHz with zero overruns and board faults. Measured Vbus
was about 40.8 V in every build; calibrated current zeros changed from roughly
2122/2129/2140 counts to 4244/4256/4282 with x2. SWD observation confirmed that
the HAL suppresses the external trigger during the second software scan.
These historical windows start at the first JEOC; add that image's first
four-rank 4.32-us scan and interrupt
latency when budgeting the complete trigger-to-control path.

A subsequent fixed/x2 0.5-RPS start was stopped by the test script's 1.5-A
current guard: measured current tracked the rising reference, while Hall
speed stayed zero. The integrated firmware's rotation timing was therefore
not validated in this run. The earlier prototype rotation results above use
different control settings.

After the automated run, the user confirmed successful motor rotation with
the installed main firmware on 2026-10-27. The timing table above remains the
stationary capture.

The final installed image in that 2026-10-27 trial was the main float/x2 build, with its startup-default
PI gains and the bridge parked: `1.2.0-f410-float`, BIN SHA-256
`c431869a8e57318b533eaa3bc690e874c03e9102f7272892ee2b30f6dd2eaadd`.

## 5. Analog front end

On IHM08M1, close the required FOC bias/gain jumpers and remove **C3/C5/C7** as
specified in UM1996. Their 15-nF capacitance with the input network gives an
approximately 9.3-us time constant and about 43 us to settle to 1%, incompatible
with short low-side windows. After removal the TSV994-to-ADC path is wideband.

An analog filter must settle inside the valid window and suit the amplifier's
load/stability requirements. A digital filter cannot repair invalid samples
or undo aliasing. VESC hardware using phase shunts and switchable analog
filters is not an electrically interchangeable model for this low-side board.

Verify the current-sensing transfer function on the target inverter. If the
sensor measures a MOSFET voltage drop instead of a shunt, the STM32 boards'
shunt and amplifier calibration do not apply. Verify current feedback
independently before tuning the fast Iq PI.

## 6. Timing, control tuning and digital filters

Distinguish the carrier rate, ADC conversion rate, ADC IRQ rate, control-frame
rate and slow-loop rate. RCR=0 produces updates at both timer extrema, even
when feedback executes once per full carrier period. F410 now has one injected
completion and one FOC update per carrier period; the removed software-double-scan
mode doubled ADC completions, not FOC updates.

Measure the complete path:

```text
PWM event -> analog aperture -> ADC completion -> IRQ latency -> FOC
          -> coherent compare write -> selected preload-transfer boundary
```

An ISR shorter than 50 us can still miss its intended compare-transfer
boundary. Include critical sections and worst-case Hall/PLL processing;
do not infer deadlines from optimization flags. Debug builds can be unsuitable
for an energized 20-kHz loop.

### Historical current-model mismatch in the removed second-order prototype

The original MOTOR_1 tuning used L=0.7 mH, R=0.658 ohm, Kp=2.1991 and
Ki=2067.168. A second-order 2-kHz filter with those gains developed a growing
roughly **1.5-kHz oscillation** after a small current step. MCU filter output
matched offline filtering of the recorded raw currents within quantization;
this was not a detected coefficient/implementation error.

A rough fit to the transient suggests an effective inductance around
0.17–0.19 mH. This is not a calibrated motor model: dead time, saturation,
sensor scaling and operating point all matter. In particular, the configured
"500-Hz bandwidth" was not proof of a real 500-Hz loop.

Both filter orders subsequently passed the stationary/pulse comparison at
**Kp=0.549775, Ki=516.792**. Small steps near zero remain dominated by the
inverter's dead zone: a zero-current integrator can retain voltage inside that
dead zone, making the next step history-dependent. For comparable captures,
the integrators were reset before each pulse. Do not identify winding R/L
from this region using an ideal PWM-to-voltage assumption.

### Portable filter implementation

`current_feedback_filter.hpp` implements a first-order low-pass filter for
both numeric profiles. The second-order implementation has been removed.
Coefficients are prepared
outside the ISR and states are reset on FOC entry/reset or an angle-offset
change. Filter Id/Iq after selecting valid measurements and applying Park.
Raw currents remain available for telemetry/protection.

Set the cutoff in the board's electrical configuration and publish it through
`BoardInfo`; the shared main selects first order for a positive cutoff and
bypass for zero. For example, the F410/IHM08M1 port uses:

```cpp
// STM32F410/Core/Inc/board_config.hpp
constexpr float CURRENT_FEEDBACK_FILTER_HZ = 2000.0f;
// BoardInfo published by the port:
info_.current_feedback_filter_hz = ihm08::CURRENT_FEEDBACK_FILTER_HZ;
```

The default board cutoff is zero (off). F410/IHM08M1 selects 2 kHz and G431
selects bypass. The cutoff follows the board even if the motor changes.
`MOTOR_1` selects its [d/q gain pairs](software.md#ordinary-dq-pi-strategy) separately.
See [current-feedback filtering](software.md#current-feedback-filtering) for
the 2026-11-11 comparison, including the quieter sound, slower current steps
and increased lower-frequency ripple. Motor PI gains are independent of this
board-owned feedback-filter setting.
The existing telemetry filter (`alpha=0.005`,
about 16 Hz at 20 kHz) is much too slow for the nominal fast feedback loop.

### Zero-current noise floor

`current_noise_floor_a` is an optional per-axis dq noise threshold; zero
disables this feature. At zero d/q current demand and near standstill
(at most 0.1 electrical 60-degree steps/s), feedback inside the threshold is
treated as zero. Both current integrators are cleared, producing a zero voltage
vector rather than retaining old duty inside the inverter dead zone.

The release threshold is 1.5 times the entry threshold: the tested setting
enters below 0.10 A on both filtered axes and resumes regulation if either
exceeds 0.15 A. Hysteresis prevents repeated transitions near the noise floor.
The raw ADC and raw dq telemetry remain available for protection/diagnosis.

Nonzero current references, including small references below the noise floor,
bypass this idle suppression. Zero-current control while rotating also stays
active, because it must generate voltage to reject back-EMF. Discarding all
small phase-current samples unconditionally would lose these properties.

In the earlier prototype comparison, at equal 2-kHz cutoffs and the reduced
PI gains, first-order filtering gave
about 28/37 mA filtered Id/Iq standard deviation; second order gave 24/31 mA.
Second order required about 1.3 us more execution window and introduced more
phase lag. With x2 acquisition the difference narrowed: approximately
26/27 mA for first order and 29/26 mA for second order in that series.

That earlier experiment recommended first order at 2 kHz, lower PI gains and
the then-available software x2 acquisition. The latter has since been removed;
current F410 builds use one scan. The historical selected configuration passed
a slow-rotation check: 0.514 RPS at a 0.5-RPS command,
about 0.634 A, no Hall faults/overruns, and a maximum processing window of
41.57 us. These results do not replace loaded or high-speed validation.

## 7. Hall, console and fault behavior

- The F410 port uses TIM5 Hall XOR capture with a 5.12-us input filter. Its
  Hall lines share a noisy motor cable. Preserve the monotonic timer when
  configuring Hall capture; resetting it on edges breaks `time_us()`.
- Keep Hall units consistent: 40 motor poles mean 20 pole pairs and 120 Hall
  edges per mechanical revolution, not 240.
- The bench uses 2-Mbaud UART with DMA RX and framed AT commands with CRC16.
  Keep parsing/formatting out of the fast ISR. Use `utility/ecu.py` for framing.
- OSC captures contain continuous samples within each buffer, with gaps
  between transmitted buffers. Analyze their spectra separately.
- Record raw phase peaks, Id and Iq as well as filtered telemetry. A filtered
  Iq limit can miss a large d-axis oscillation.
- Distinguish break, software overcurrent, ADC failure, loop overrun and Hall
  faults. On F410, a latched board fault requires reset to re-arm.
- The experimental 1.2-A guard is enabled only by the automated experiment
  script. It previously blocked a manual `monitor.py` start and must not be
  confused with hardware BKIN or the normal 25-A software threshold.
- `CUR=0` and `SPD=0` leave feedback active when the drive is enabled. Use
  `DMODE=2` to request neutral at the end of a run; `DMODE=3` arms the
  motion-dependent parking brake.

## 8. Bring-up and verification order

1. Check the board schematic, MCU identity, pin aliases, driver polarities,
   memory map, clocks and startup/fault gate levels.
2. Bring up the console, timebase and acquisition with the bridge disabled.
   Verify raw channels, offsets, current-sum scaling and plausible Vbus/NTC.
3. Verify timer frequency, dead time, the ADC trigger and compare-transfer
   boundary. Confirm all retained sample apertures over angle/modulation.
4. Run host tests, then measure the real optimized ISR/whole-frame budget.
5. At standstill, compare bridge-disabled readings with the response to a
   zero-current target. Capture raw and filtered currents together. Check
   startup validity separately.
6. Use small bounded current steps, then rotation and load to validate tuning,
   signs, saturation recovery, sampling transitions and protection behavior.
7. End a bench run with `SPD=0`, `CUR=0`, `DMODE=2`; report any latched fault
   and the exact installed image/settings.

Relevant host suites:

- `tests/test_command_processor/run.sh`: the real shared main linked without
  AT/CRC, generic lifecycle ordering and silent defaults, float/fixed and
  manual throttle on/off.
- `tests/test_control/run.sh float|fixed|numeric-fixed`: AT framing split at
  every byte/CRC boundary, malformed CRC recovery, default telemetry and
  generic lifecycle/capture dispatch. Set `LIBECU_OSC_BUFFER_SIZE=256` to check
  the smaller capture-buffer configuration as well.
- `tests/test_current_filter/run.sh`: measured gain/phase, DC initialization,
  reset, delayed-loop step/reversal/saturation recovery, and noise-floor
  hysteresis/zero-vector behavior without masking real demands, float and fixed.
- `tests/test_foc/run.sh float|fixed`: transforms, PWM, current signs and FOC.
- `tests/test_f410_sampling/run.sh`: retained-shunt aperture margins.
- `tests/test_f410_adc/run.sh`: actual HAL against anonymous fake MMIO;
  single-scan frames, 12-bit scaling and raw-current protection
  in float/fixed builds.
- `tests/test_adc_scaling/run.sh float|fixed`: injected sums and regular-channel
  isolation; also use `tests/test_numeric_adc/run.sh` when changing formats.
- Hall/open-loop/control suites described in the README for those interfaces.

Board-specific wiring and setup are documented in
[NUCLEO_F410RB_IHM08M1.md](NUCLEO_F410RB_IHM08M1.md).
