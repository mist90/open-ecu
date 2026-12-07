# Motor calibration in the FOC and speed loops

Run `bash tests/test_motor_calibration/run.sh` from `open-ecu`. The test drives
the real `FocAlgorithm::updateNative` at 16 kHz with known phase currents,
independently signed Hall speeds, torque requests and both drive directions.
It checks the d/q proportional voltage and the voltage retained by each
integrator when the error vanishes across a change in speed. The `MOTOR_1`
fixture also checks that requesting d/q decoupling fails and leaves it off.
The JK42 fixture enables decoupling and checks the sign and magnitude of the
back-EMF voltage at zero current in both directions.

The test runs float and fixed point for MOTOR_1 and JK42. Different proportional and
integral gain ratios distinguish the two axes at rest and in both directions. An invalid
q gain must preserve both axes' previous gains and integrators. The standalone generic
FOC can also accept one common pair.

Related regressions:

* `tests/test_pi_interface/run.sh` checks each motor's calibrated speed PI in float and fixed:
  applied current and stored integral must match the trapezoidal response as feedback changes sign.
  It also checks the positive speed-PI integral cap:
  12 A through 0.125 mechanical rev/s (including reverse motion in the
  commanded-direction frame), then +16 A per rev/s up to the board/motor
  current rail. The JK42 fixture keeps its configured integral limit.
* `tests/test_command_processor/run.sh` boots the shared main and verifies
  an explicitly rated 20 A board, a 45 A board, lower board limits, both motor
  limits and the independent −6 A braking floor.
* `tests/test_control/run.sh float|fixed|numeric-fixed` checks constant gains across
  signed speeds on both motors. It compares current on each PI tick, including
  saturation and back-calculation on MOTOR_1, and checks live `AT+SPID` edits and readback after restart.
  The [100/500 Hz comparison](../test_speed_pi_rate/README.md) drives the speed
  controller with the same 100 Hz measured feedback in both runs.
