# `BldcController` I/O contract: one current-loop tick, `in` and `out`

The controller keeps one `MotorIo` object. Each field has a designated writer.

| Writer | Fields and timing |
|---|---|
| Command interface | Writes the mechanical control mode, direction, algorithm, speed or current setpoint, and prepared open-loop field rate to `in`. It validates and converts commands before entering `CriticalSection`, then publishes related values together in one short critical section. |
| Slow control loop | Writes temperature, filtered mechanical speed and the next current setpoint to `in`. Feedback, the speed setpoint ramp, the integral limit and regular telemetry update at 100 Hz. By default, the speed PI produces a current command at 1 kHz on STM32. |
| Current-loop interrupt | Reads commands directly from `in` and writes results directly to `out`: phase currents and bus voltage, Hall state, `pll` angle and speed, open-loop field phase, and electrical control outputs. |

On a port with an active brake profile, `getDriveMode()` returns the selected direction or `PARKING`.
`in.drive_mode` and `getEffectiveDriveMode()` describe the mode the PWM loop executes.
A protection may therefore leave `FORWARD` selected with the bridge off and the current request at zero.

1. **State between ticks.** There is no separate status object, intermediate PWM
   frame or per-tick copy of results. Integrators, filters, fractional accumulators
   and protection state carry over to the next tick. A manual `Kp` change via `AT+SPID`
   adjusts the integral to preserve the last current command at the same speed
   error. Retuning the current PI resets its history.
2. **Current acquisition.** The PWM hardware triggers injected ADC conversions
   on phases U/V/W. F410 enters on injected ADC completion; G431 reads the dual
   injected results on the down-counting TIM1 update. Both call `pwmInterruptHandler()`
   once per current period. See the [STM32 interrupt paths](CURRENT_FRAME.md).
3. **Hall tracking and protection.** EXTI marks each Hall transition. For
   `MOTOR_1` it also records the timestamp and sector. The 100 Hz loop computes
   mechanical speed from a qualified turn of six sector intervals. For fast
   low-speed feedback it uses the most recent of those intervals, bounded by
   the time since the last edge.
   The current-loop handler advances the PLL with exactly one `updateTick()`
   per tick, including in `NEUTRAL` while samples continue to arrive. It does not mask
   `BRK`, and a cancelled tick cannot re-enable the bridge.
4. **Control modes.** Both six-step and FOC regulate current; the speed PI
   outputs amperes. There is no `VOLTAGE_MODE`, direct duty-cycle setpoint or
   speed-to-voltage PI tuning. The AT console returns `ERROR`
   for reads and writes of `AT+EMODE` and `AT+DUT`; clients do not send them.
   Each port selects open-loop and six-step support in `ecu_config.hpp`. Duty cycle, bus
   voltage (`Vbus`) and d/q voltages (`Vd`/`Vq`) are telemetry outputs.
5. **Feedback and telemetry.** `out.pll.angle_steps` holds the rotor angle;
   `out.field` holds the open-loop field phase. `out.pll.speed_steps_s` is the
   electrical speed. `in.current_speed_rps` is its filtered mechanical equivalent
   for the monitor and protection checks. `in.velocity_feedback_rps` is the
   mechanical speed used for the outer PI's error and upper
   integral limit. Both `in` speed fields update at 100 Hz. A port can narrow
   both PI output limits using measured current. See [Hall-period and PLL speed selection](software.md#speed-loop-tuning).
   A scalar AT query reads one value; a composite report snapshots only the
   fields it needs under protection. The oscilloscope captures results after
   the tick completes.
6. **Verification.** Host tests cover rejection of the removed commands,
   floating- and fixed-point arithmetic, FOC, six-step and open-loop field
   operation, and PI update rates and gains. Hardware timing must be measured
   on the target board.
