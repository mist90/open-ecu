# Scooter speed PI cadence: 100 vs 500 Hz

`./tests/test_speed_pi_rate/run.sh [trace-directory]` builds the same real fixed-point
controller twice. The fixture runs the control scheduler at 500 Hz in both builds; only the speed PI rate differs.
Temperature, speed feedback, shaped error, target ramp and rolling integral limit update once
per 10 ms. At 500 Hz the intermediate PI calls immediately publish current using those held
observations and the live inner-loop saturation sign.

Each case requests 155 rpm from rest and holds for 40 s on a free wheel or an 80 kg
equivalent load. From standstill through the final hold, the test reads back the
[MOTOR_1 speed PI gains](../../docs/software.md#motor_1-defaults) on every SysTick:
the same 46/20 pair applies at both rates.
The speed reference rises at 2 RPS/s in all four rate/load combinations.
A 250 Hz first-order current actuator and integrated mechanics generate Hall events;
no mechanical speed or ideal angle is injected
into `BldcController`. Raw Hall timing and the downstream PLL run independently.

The summary samples model wheel speed and the **selected PI feedback**, not monitor
speed, on the same 100 Hz grid. It reports 10/200-ms speed differences, acceleration
from consecutive 200-ms Hall count windows, launch `t90` (first crossing, **not**
settling), peak overshoot and final 5-s peak-to-peak. The optional two traces use a
common 2-ms grid. The `kp,ki` fields report the controller's gains in both the
traces and the summary. The test checks the number of PI ticks and temperature
reads, the immediate publication of intermediate current requests, and both current rails.
At each PI rate the loaded wheel must accelerate more slowly and reach 90% later
than the free wheel. Both must stay within 2% of 155 rpm over the final 5 s, with
mean wheel and feedback speeds within 0.05 RPS. To exercise actual generated voltages,
filtered current feedback, sudden load/release and small speed steps, use the
[FOC/PMSM dynamics fixture](../test_speed_dynamics/README.md).

With 46/20 and the production Hall feedback, both loads stay inside the final
151.9–158.1 rpm window at both PI rates. The free wheel averages 155.00 rpm, with
1.04 rpm peak-to-peak at 100 Hz and 1.16 rpm at 500 Hz. The 80 kg load averages
155.00 / 154.99 rpm with 0.07 / 0.06 rpm peak-to-peak, respectively.
