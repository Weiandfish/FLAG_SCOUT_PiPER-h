"""Offline SCOUT MINI Omni controller tests. No drivers or middleware required."""

from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

from deploy.agilex_tuning import scout_omni_controller as omni


STOP = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
SAFE = omni.PRESETS["safe_bringup"]
AGILE = omni.PRESETS["agile_omni"]


def hold(controller, velocity, ticks=100):
    for i in range(ticks):
        now = i * controller.dt
        controller.set_command(*velocity, now=now)
        output = controller.step(now)
    return output


class ControllerTest(unittest.TestCase):
    def test_eleven_directions(self):
        s = 0.08
        d = s / math.sqrt(2)
        expected = {
            "forward": (s, 0, 0), "backward": (-s, 0, 0),
            "strafe_left": (0, s, 0), "strafe_right": (0, -s, 0),
            "turn_left": (0, 0, s), "turn_right": (0, 0, -s),
            "diag_fl": (d, d, 0), "diag_fr": (d, -d, 0),
            "diag_bl": (-d, d, 0), "diag_br": (-d, -d, 0),
            "stop": (0, 0, 0),
        }
        for action, goal in expected.items():
            with self.subTest(action=action):
                c = omni.OmniResponseController()
                for i in range(20):
                    c.command_direction(action, s, now=i * c.dt)
                    out = c.step(i * c.dt)
                self.assertEqual(set(out), set(STOP))
                for key, value in zip(STOP, goal):
                    self.assertAlmostEqual(out[key], value)

    def test_direction_default_clock_and_rejections(self):
        c = omni.OmniResponseController()
        with patch.object(omni.time, "monotonic", return_value=42.0):
            c.command_direction("forward", 0.1)
        self.assertGreater(c.step(42.0)["vx"], 0)
        for args in (("unknown", 1), ("forward", -1), ("forward", math.nan)):
            with self.assertRaises(ValueError):
                c.command_direction(*args, now=42.01)
            self.assertEqual(c.step(42.01), STOP)

    def test_vector_limit_and_yaw(self):
        for scale in (1, 1e307):
            out = hold(omni.OmniResponseController(AGILE), (3 * scale, -4 * scale, -50))
            self.assertAlmostEqual(out["vx"] / out["vy"], -0.75)
            self.assertAlmostEqual(math.hypot(out["vx"] / AGILE.max_vx,
                                              out["vy"] / AGILE.max_vy), 1)
            self.assertEqual(out["wz"], -AGILE.max_wz)

    def test_invalid_inputs_drop_previous_motion(self):
        for bad in (math.nan, math.inf, -math.inf, True, "1", 10 ** 400):
            for axis in range(4):
                c = omni.OmniResponseController()
                hold(c, (0.1, 0, 0), ticks=3)
                args = [0.1, 0, 0, 0.06]
                args[axis] = bad
                with self.assertRaises(ValueError):
                    c.set_command(*args[:3], now=args[3])
                self.assertEqual(c.step(0.08), STOP)

    def test_deadzone_at_rest_after_braking_and_during_estop(self):
        p = replace(SAFE, deadzone_comp_vx=0.01, deadzone_comp_vy=0.02,
                    deadzone_comp_wz=0.03)
        c = omni.OmniResponseController(p)
        out = hold(c, (0, -0.01, 0), ticks=10)
        self.assertLess(out["vy"], -0.01)
        self.assertEqual((out["vx"], out["wz"]), (0, 0))
        for i in range(10, 50):
            c.command_direction("stop", 0, now=i * c.dt)
            out = c.step(i * c.dt)
            if i >= 13:
                self.assertEqual(out, STOP)
        c.set_command(0.1, 0.1, -0.1, now=1)
        self.assertNotEqual(c.step(1), STOP)
        self.assertEqual(c.trigger_estop(), STOP)
        self.assertEqual(c.step(1), STOP)

    def test_calibration_order_and_relimiting(self):
        p = replace(AGILE, ff_scale_vx=1.5, ff_scale_vy=2, ff_scale_wz=0.5,
                    cross_coupling=((1, 0.1, 0), (0, 1, -0.2), (-0.1, 0, 1)))
        out = hold(omni.OmniResponseController(p), (0.2, 0.1, 0.4))
        self.assertAlmostEqual(out["vx"], 0.32)
        self.assertAlmostEqual(out["vy"], 0.16)
        self.assertAlmostEqual(out["wz"], 0.17)
        out = hold(omni.OmniResponseController(p), (0, 0.65, 0))
        self.assertAlmostEqual(math.hypot(out["vx"] / p.max_vx, out["vy"] / p.max_vy), 1)

    def test_acceleration_braking_reversal_and_duplicate_steps(self):
        c = omni.OmniResponseController(AGILE)
        c.set_command(0.3, 0.3, 1, now=0)
        first = c.step(0)
        self.assertEqual(first, {"vx": 0.02, "vy": 0.024, "wz": 0.04})
        self.assertEqual(c.step(0), first)
        c.step(0.02)
        c.set_command(-0.3, -0.3, -1, now=0.04)
        braking = c.step(0.04)
        self.assertAlmostEqual(braking["vx"], 0.008)
        self.assertAlmostEqual(braking["vy"], 0.012)
        self.assertAlmostEqual(braking["wz"], 0.02)
        self.assertEqual(c.step(0.06), STOP)
        self.assertTrue(all(v < 0 for v in c.step(0.08).values()))

    def test_transition_stays_inside_ellipse_and_slew_limits(self):
        p = replace(AGILE, max_decel_x=0.1)
        c = omni.OmniResponseController(p)
        previous = hold(c, (1, 0, 0))
        for i in range(100, 550):
            now = i * c.dt
            c.set_command(0, 1, 0, now=now)
            out = c.step(now)
            self.assertLessEqual(math.hypot(out["vx"] / p.max_vx, out["vy"] / p.max_vy),
                                 1 + 1e-12)
            self.assertLessEqual(abs(out["vx"] - previous["vx"]), p.max_decel_x * c.dt + 1e-12)
            self.assertLessEqual(abs(out["vy"] - previous["vy"]), p.max_accel_y * c.dt + 1e-12)
            previous = out
        self.assertAlmostEqual(previous["vy"], p.max_vy)

    def test_estop_latched_until_clear_and_new_command(self):
        c = omni.OmniResponseController()
        self.assertTrue(all(hold(c, (1, 1, 1)).values()))
        self.assertEqual(c.trigger_estop(), STOP)
        self.assertEqual(c.step(1.98), STOP)
        c.set_command(1, 1, 1, now=2.0)
        self.assertEqual(c.step(2.0), STOP)
        c.clear_estop()
        self.assertEqual(c.step(2.02), STOP)
        c.set_command(1, 0, 0, now=2.04)
        self.assertAlmostEqual(c.step(2.04)["vx"], SAFE.max_accel_x / SAFE.cmd_hz)

    def test_host_timeout_and_fresh_heartbeat(self):
        for elapsed in (0.25, 0.26, 0.51):
            c = omni.OmniResponseController()
            c.set_command(1, 1, 1, now=0)
            self.assertNotEqual(c.step(0), STOP)
            c.set_command(1, 1, 1, now=0.2)
            self.assertNotEqual(c.step(0.4), STOP)
            self.assertEqual(c.step(0.2 + elapsed), STOP)
            self.assertEqual(c.step(1.0), STOP)

    def test_bad_or_reversed_clock(self):
        for now in (math.nan, math.inf, 0.5):
            c = omni.OmniResponseController()
            c.set_command(1, 0, 0, now=1.0)
            with self.assertRaises(ValueError):
                c.step(now)
            self.assertEqual(c.step(1.1), STOP)

    def test_early_late_and_stale_ticks(self):
        c = omni.OmniResponseController()
        c.set_command(0.1, 0, 0, now=0)
        first = c.step(0)["vx"]
        early = c.step(0.001)["vx"]
        self.assertAlmostEqual(early - first, 0.001 * SAFE.max_accel_x)
        late = c.step(0.2)["vx"]
        self.assertAlmostEqual(late - early, c.dt * SAFE.max_accel_x)
        # No step occurred during the outage. A fresh command must start from rest.
        c.set_command(0.1, 0, 0, now=0.6)
        self.assertAlmostEqual(c.step(0.6)["vx"], first)


class PresetAndBenchmarkTest(unittest.TestCase):
    def test_yaml_all_fields_match(self):
        self.assertEqual(omni.load_presets(), omni.PRESETS)
        raw = omni.PRESETS_PATH.read_text(encoding="utf-8")
        data = json.loads(raw.split("\npresets:\n")[1])
        self.assertEqual(data, json.loads(json.dumps({k: asdict(v) for k, v in omni.PRESETS.items()})))
        self.assertIn("需完成空载与地面打滑实测后解锁", raw)
        self.assertIn("velocity_smoother:", raw)
        self.assertIn("dwb_core::DWBLocalPlanner", raw)

    def test_profile_validation_and_fast_demo_gate(self):
        for fields in (dict(max_vy=0), dict(max_accel_wz=math.inf), dict(max_decel_y=-1),
                       dict(host_timeout_s=0.5), dict(cmd_hz=10), dict(deadzone_comp_vx=-0.1),
                       dict(ff_scale_vy=math.nan), dict(cross_coupling=[[1, 0]]),
                       dict(cross_coupling=[[1, 0, math.nan]] * 3)):
            with self.assertRaises(ValueError):
                replace(SAFE, **fields)
        with self.assertRaisesRegex(ValueError, "需完成空载与地面打滑实测后解锁"):
            omni.OmniResponseController("fast_demo")
        omni.OmniResponseController("fast_demo", simulation_only=True)

    def test_benchmark_cli(self):
        run = subprocess.run([sys.executable, "-B", "-S", "-m", omni.__name__, "--benchmark"],
                             cwd=Path(__file__).resolve().parents[1], capture_output=True,
                             text=True, check=True, timeout=10)
        data = json.loads(run.stdout)
        self.assertEqual(data["mode"], "SIMULATION_ONLY")
        self.assertEqual(data, json.loads(json.dumps(omni.run_omni_benchmark())))
        for group in ("common_step", "profile_limits"):
            self.assertEqual(set(data[group]), {"safe_bringup", "agile_omni", "fast_demo"})
            for row in data[group].values():
                self.assertEqual(row["estop"]["estop_zero_latency_s"], 0)
                self.assertGreater(row["estop"]["settling_time_s"], 0)
                self.assertAlmostEqual(row["lateral_lag_vs_forward_s"],
                                       row["strafe_left"]["t90_s"] - row["forward"]["t90_s"])
                for action in ("forward", "strafe_left", "turn_left", "diag_fl"):
                    case = row[action]
                    self.assertGreater(case["peak_slip_index"], 0)
                    self.assertGreater(case["rise_time_10_90_s"], 0)
                    self.assertLessEqual(case["t90_s"], case["settling_time_s"])
        for row in data["common_step"].values():
            self.assertGreater(row["lateral_lag_vs_forward_s"], 0)
            self.assertLess(row["strafe_left"]["steady_speed"], row["forward"]["steady_speed"])


if __name__ == "__main__":
    unittest.main()
