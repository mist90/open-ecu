#!/usr/bin/env python3
"""Check the STM32 current-PI study against its imposed brake and wheel mechanics."""
import csv
import io
import math
import os
from pathlib import Path
import subprocess
import unittest


HERE = Path(__file__).resolve().parent


def simulate(peak_nm):
    env = dict(os.environ, DYNAMICS_PORT="STM32F410", SPEED_PI_HZ="1000", NUMERIC_PROFILE="fixed")
    output = subprocess.check_output(
        ["sh", HERE / "run.sh", "--current-pi", str(peak_nm), ".549775", "516.792", ".008590234375", "8.074875"],
        text=True, env=env)
    return list(csv.DictReader(io.StringIO(output)))


class TestCurrentPiStudy(unittest.TestCase):
    def test_brake_windows_and_torque(self):
        first_plateaus = []
        seconds = {"approach": 12, "steady": 3, "pulse": 2, "release": 3, "triangle": 4,
                   "load-settle": 12, "loaded-steady": 3}
        expected = {(kg, target, window) for kg in (0, 80) for target in (.5, 1, 1.5, 2, 2.5, 3, 3.5, 4, 5, 6)
                    for window in seconds}
        for peak in (0, 1.11024):
            rows = simulate(peak)
            self.assertEqual(len(rows), len(expected))
            seen = set()
            first_plateaus.append([r for r in rows if r["target_rps"] == "0.5" and r["window"] == "steady"])
            for r in rows:
                kg, target, window = float(r["kg"]), float(r["target_rps"]), r["window"]
                seen.add((kg, target, window))
                self.assertEqual(int(r["frames"]), 20000 * seconds[window])
                held = window in ("pulse", "load-settle", "loaded-steady")
                self.assertAlmostEqual(float(r["load_min_Nm"]), peak if held else 0)
                self.assertAlmostEqual(float(r["load_max_Nm"]), peak if held or window == "triangle" else 0)
                span, rms = float(r["torque_pp_Nm"]), float(r["torque_ac_rms_Nm"])
                self.assertGreaterEqual(rms, 0)
                self.assertLessEqual(rms, span / 2 + 1e-8)
                if target == 3 and window in ("triangle", "loaded-steady"):
                    radius, kt = .760 / math.tau, .37008
                    speed_error = float(r["wheel_max_error_rpm"]) / 60
                    self.assertLess(speed_error, target)
                    mean_brake = peak / 2 if window == "triangle" else peak
                    resistance = kt * (.656 + .0484 * target) + .008 * kg * 9.80665 * radius + mean_brake
                    inertia = .00625 + kg * radius**2
                    acceleration = math.tau * float(r["wheel_pp_rpm"]) / (60 * seconds[window])
                    self.assertAlmostEqual(float(r["torque_mean_Nm"]), resistance,
                                           delta=inertia * acceleration + kt * .0484 * speed_error + .001)
                    self.assertGreater(rms, 0)
            self.assertEqual(seen, expected)
        self.assertEqual(first_plateaus[0], first_plateaus[1])


if __name__ == "__main__":
    unittest.main()
