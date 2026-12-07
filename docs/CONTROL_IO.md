# `BldcController` I/O contract: one current-loop tick, `in` and `out`

`BldcController::io()` returns a read-only reference to one native
[`MotorIo`](../libecu/include/motor_io.hpp). A control tick reads commands and
writes results in place: there is no second status object to publish or
per-period frame to copy. PI integrators, filter history and phase accumulators
persist between calls.

| Writer | Fields it updates |
|---|---|
| Command interface | Requested drive mode, `in.control_mode`, `in.algorithm`, traction demands and the prepared open-loop field rate. |
| SysTick | `in.current_speed_rps`, `in.velocity_feedback_rps`, `in.temperature_c` and the current demand for velocity control or active braking. |
| Drive mode and protection logic | Effective `in.drive_mode` and `in.braking`; a gate-off also clears the traction demands. |
| Current interrupt | `out.measured_position`, `out.hall`, `out.pll`, `out.field` and `out.electrical`: shunts, bus voltage, d/q results, phase duties and saturation. |

Setters validate and convert commands before publishing related values in
one short critical section. Mode transitions may also seed or reset state.
`setControlMode()` and `setAlgorithm()` return `false` for an unknown or
compiled-out selection and leave the PWM and regulator state intact.
`in.field_rate` and `out.field` exist only when open loop is enabled
(see the [port configuration](PORTING_GUIDE.md#1-port-boundary)).
On STM32, the speed PI runs at 1 kHz by default; mechanical feedback, temperature,
the setpoint ramp and the rolling integral limit update at 100 Hz.

## Requested and effective drive modes

`getDriveMode()` and [`AT+DMODE?`](AT_COMMANDS.md#drive-mode-atdmode) report the
requested mode. `getEffectiveDriveMode()` reads `io().in.drive_mode`, the mode
the current loop actually executes. For example, with PARKING selected, the
effective mode is NEUTRAL at rest and PARKING while resisting a push. A
suspended drive may still have FORWARD or REVERSE selected. The service and
undervoltage brakes use the FORWARD coordinate frame for both wheel directions.

`in.braking` means a parking or protective brake is active. The controller then
uses the Hall/PLL rotor angle and FOC (`in.usesFoc()` is true and `in.openLoop()`
is false), independent of the traction settings in `in.control_mode` and
`in.algorithm`. Read `in.target_current` for the actual brake demand and
`in.target_speed_rps` for the service brake's decreasing mechanical speed reference.

`suspendDrive()` gates off the bridge and clears the speed demand, current
demand and PI history. Releasing a stop does not rearm traction: the caller
must request a direction and supply a fresh demand. To publish an input sampled
outside a critical section, read `driveSuspension()` before sampling, then
compare it again under the lock used to rearm and commit. If the sequence
changed, a gate-off or a brake handover intervened: discard that sample.

## Which signal drives the motor?

In velocity mode (`AT+MODE=1`), `AT+SPD` is a mechanical speed request and the
speed PI sets the current demand in amperes. In torque mode (`MODE=2`),
`AT+CUR` supplies that demand. Open loop (`MODE=0`) also regulates `CUR`, but
`SPD` sets the rate of a generated field. The Hall-derived angle in
`out.pll.angle_steps` and electrical speed in `out.pll.speed_steps_s` still
describe the **rotor**. `in.current_speed_rps` is the filtered mechanical
speed in revolutions per second, signed relative to the drive direction.
For MOTOR_1, `in.velocity_feedback_rps` uses qualified Hall periods for the outer PI's
speed error and rolling integral limit. Once a full electrical turn is qualified, the
most recent sector supplies the PI speed at low speed; faster turns use the full period.
The monitor and standstill gates retain the independently filtered PLL speed.
The Hall capture IRQ dates transitions; period arithmetic and filtering run
at 100 Hz. See [PLL angle and Hall speed](software.md#implemented-pll-angle-and-hall-speed).
With the bridge off, acquisition can continue tracking the coasting rotor.

Six-step regulates the conducting shunt; FOC regulates d/q current. `v_d`,
`v_q` and phase duties are outputs. Reads and writes of the former `AT+EMODE`
and `AT+DUT` commands return `ERROR`. A live `AT+SPID` change to `Kp` adjusts the integral
to preserve the last current command at the same error. Changing current-PI gains
resets that regulator's history.

## Reading a result

- Foreground readers copy only the fields they need under `CriticalSection`,
  then format or transmit after releasing it. The reference from `io()` alone
  does not freeze a sample.
- `AT+CUR?` reads the target. `AT+STATUS?` includes measured Id/Iq; its
  second field is the literal `1` for wire compatibility. `reportedDuty()` is
  six-step applied duty or, when enabled, FOC modulation computed on the slow
  tick. The individual FOC phase duties are updated on **every** current tick.
- A board can attach a [`MeasuredDqMonitor`](../libecu/include/measured_dq_monitor.hpp)
  to read an eight-sample mean of filtered Id/Iq in signed Q20 amperes. The
  100-Hz service samples before standstill noise suppression. A verified parked
  bridge reports zero; an incomplete window or unavailable measurement reports
  `INT32_MIN` on both axes. The STM32 AT status and scope use their existing samples.
- Both STM32 ports call `pwmInterruptHandler()` once per full PWM period.
  That tick advances the rotor PLL even in `NEUTRAL` while sampling continues.
  A break can cancel the tick; a cancelled tick cannot re-enable the bridge.
  The board passes `controller.io()` to `captureCurrentSample()` only after
  a successful tick and only if `wantsCurrentSample()` is true. AT records
  the sample there and transmits it later in the foreground.

See [the two STM32 interrupt paths](CURRENT_FRAME.md), the
[FOC handoff](FOC_HANDOFF.md) and the [AT wire format](AT_COMMANDS.md).
