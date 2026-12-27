"""Deterministic Robot Studio previews. No hardware or wall-clock sleeps."""

import json
import math
import unittest

from deploy.robot_studio.base_sdk import BASE_DRIVE_MODES, WHEELBASE_M, ScoutBaseSDK


STOP = dict(vx=0.0, vy=0.0, wz=0.0)
ORIGIN = dict(x=0.0, y=0.0, yaw=0.0)


class BaseSDKTest(unittest.TestCase):
    def setUp(self):
        self.base = ScoutBaseSDK("base_0", serial="0049003E4548570120353731")

    def assertStopped(self, state):
        self.assertEqual(state["target_vel"], STOP)
        self.assertEqual(state["cmd_vel"], STOP)
        self.assertFalse(state["macro_running"])
        self.assertIsNone(state["macro_name"])

    def test_contract_and_independent_slots(self):
        self.assertEqual(BASE_DRIVE_MODES, (
            "omni_direct", "crab_walk", "pivot_turn", "ackermann_sim",
            "orbit_target", "figure8_demo", "square_patrol",
        ))
        first = self.base.get_state()
        self.assertEqual(set(first), set(
            "base_id model serial simulated connected wheels preset drive_mode can_ready "
            "fault_code fault_bits battery_voltage_v estop_active cmd_vel target_vel pose "
            "orbit_params macro_name macro_running last_message trail".split()
        ))
        self.assertEqual(first["model"], "SCOUT MINI")
        self.assertEqual(first["serial"], "0049003E4548570120353731")
        self.assertEqual(first["pose"], ORIGIN)
        self.assertStopped(first)
        other = ScoutBaseSDK("base_1", wheels="mecanum")
        other.set_drive_mode("orbit_target")
        other.step_sim()
        state = other.get_state()
        self.assertEqual(state["base_id"], "base_1")
        saved = json.loads(json.dumps(state, allow_nan=False))
        for key in ("pose", "cmd_vel", "target_vel", "orbit_params"):
            state[key].clear()
        state["trail"][0][0] = 99
        state["fault_bits"].append("fake")
        self.assertEqual(other.get_state(), saved)
        other.estop()
        self.assertEqual(self.base.get_state(), first)

    def test_omni_direct_limits_ramps_and_heartbeat(self):
        b = self.base
        b.set_wheels("mecanum")
        b.set_preset("agile_omni")
        b.set_drive_mode("omni_direct")
        target = b.command_vel(2, -2, 3)["target_vel"]
        self.assertAlmostEqual(math.hypot(target["vx"] / 0.8, target["vy"] / 0.65), 1)
        self.assertEqual(target["wz"], 1.4)
        b.step_sim(0.01)
        self.assertEqual(b.get_state()["cmd_vel"], STOP)
        b.step_sim(0.01)
        self.assertEqual(b.get_state()["cmd_vel"], dict(vx=0.02, vy=-0.024, wz=0.04))
        b.step_sim(0.18)
        b.command_vel(2, -2, 3)
        b.step_sim(0.249)
        self.assertGreater(b.get_state()["cmd_vel"]["vx"], 0.4)
        b.step_sim(0.001)
        self.assertStopped(b.get_state())
        pose = b.get_state()["pose"]
        b.step_sim(1)
        self.assertEqual(b.get_state()["pose"], pose)

    def test_all_directions_and_normalized_diagonals(self):
        self.base.set_wheels("mecanum")
        d = 0.1 / math.sqrt(2)
        expected = {
            "forward": (0.1, 0, 0), "backward": (-0.1, 0, 0),
            "strafe_left": (0, 0.1, 0), "strafe_right": (0, -0.1, 0),
            "turn_left": (0, 0, 0.1), "turn_right": (0, 0, -0.1),
            "diag_fl": (d, d, 0), "diag_fr": (d, -d, 0),
            "diag_bl": (-d, d, 0), "diag_br": (-d, -d, 0),
            "stop": (0, 0, 0),
        }
        for action, vector in expected.items():
            with self.subTest(action=action):
                goal = self.base.command_direction(action, 0.1)["target_vel"]
                self.assertEqual(goal, dict(zip(("vx", "vy", "wz"), vector)))

    def test_standard_rejects_lateral_motion_and_wheel_change_clears_history(self):
        b = self.base
        for action in ("strafe_left", "strafe_right", "diag_fl", "diag_br"):
            with self.assertRaisesRegex(ValueError, "普通轮"):
                b.command_direction(action)
        with self.assertRaisesRegex(ValueError, "横移"):
            b.command_vel(0, 1e-12, 0)
        for mode in ("crab_walk", "orbit_target"):
            with self.assertRaisesRegex(ValueError, "麦轮"):
                b.set_drive_mode(mode)
            b.set_wheels("mecanum")
            b.set_drive_mode(mode)
            if mode == "crab_walk":
                b.command_direction("strafe_right")
            b.step_sim(0.1)
            self.assertNotEqual(b.get_state()["cmd_vel"]["vy"], 0)
            state = b.set_wheels("standard")
            self.assertEqual(state["drive_mode"], "omni_direct")
            self.assertStopped(state)
            b.step_sim()
            self.assertStopped(b.get_state())

    def test_fast_demo_requires_explicit_unlock(self):
        with self.assertRaisesRegex(ValueError, "fast_demo"):
            ScoutBaseSDK("base_1", preset="fast_demo")
        for flag in (False, 1, "true"):
            with self.assertRaisesRegex(ValueError, "unlock_fast"):
                self.base.set_preset("fast_demo", unlock_fast=flag)
        self.assertEqual(self.base.get_state()["preset"], "safe_bringup")
        state = self.base.set_preset("fast_demo", unlock_fast=True)
        self.assertEqual(state["preset"], "fast_demo")
        self.assertEqual(self.base.command_vel(2, 0, 0)["target_vel"]["vx"], 1.1)
        self.assertStopped(self.base.set_preset("safe_bringup"))

    def test_crab_and_pivot_have_no_residual_motion(self):
        b = self.base
        b.set_wheels("mecanum")
        b.set_drive_mode("crab_walk")
        self.assertEqual(b.command_vel(0.08, -0.05, 1)["target_vel"]["wz"], 0)
        b.step_sim(0.2)
        before = b.get_state()["pose"]
        self.assertGreater(before["x"], 0)
        self.assertLess(before["y"], 0)
        self.assertEqual(before["yaw"], 0)
        b.set_drive_mode("pivot_turn")
        goal = b.command_vel(0.1, 0.1, -0.2)["target_vel"]
        self.assertEqual(goal, dict(vx=0, vy=0, wz=-0.2))
        b.step_sim(0.2)
        after = b.get_state()["pose"]
        self.assertEqual((after["x"], after["y"]), (before["x"], before["y"]))
        self.assertLess(after["yaw"], 0)

    def test_ackermann_reverse_and_saturation(self):
        b = self.base
        b.set_wheels("mecanum")
        for vx, steer in ((0.05, 0.3), (-0.05, 0.3), (1, -1.2), (0, 0.4)):
            b.set_drive_mode("ackermann_sim")
            for _ in range(5):
                goal = b.command_vel(vx, 0.1, 0.2, steer_rad=steer)["target_vel"]
                for _ in range(10):
                    b.step_sim(0.02)
                    cmd = b.get_state()["cmd_vel"]
                    self.assertAlmostEqual(cmd["wz"], cmd["vx"] * math.tan(steer) / WHEELBASE_M)
            for v in (goal, b.get_state()["cmd_vel"]):
                self.assertEqual(v["vy"], 0)
                self.assertAlmostEqual(v["wz"], v["vx"] * math.tan(steer) / WHEELBASE_M)
                self.assertLessEqual(abs(v["wz"]), 0.4)
                self.assertGreaterEqual(v["vx"] * vx, 0)

    def test_ackermann_brakes_before_reversing_with_opposite_steer(self):
        b = self.base
        b.set_drive_mode("ackermann_sim")
        b.command_vel(0.1, 0, 0, steer_rad=0.5)
        b.step_sim(0.2)
        b.command_vel(-0.1, 0, 0, steer_rad=-0.5)
        samples = []
        for _ in range(12):
            b.step_sim(0.02)
            samples.append(b.get_state()["cmd_vel"])
        self.assertIn(STOP, samples)
        self.assertLess(samples[-1]["vx"], 0)
        self.assertGreater(samples[-1]["wz"], 0)

    def test_fixed_ticks_independent_of_hub_refresh_rate(self):
        for mode in ("orbit_target", "figure8_demo", "square_patrol"):
            a = ScoutBaseSDK("base_0", wheels="mecanum")
            b = ScoutBaseSDK("base_1", wheels="mecanum")
            for base in (a, b):
                base.set_drive_mode(mode, radius_m=0.25, direction=-1)
            a.step_sim(9)
            for _ in range(100):
                for dt in (0.012, 0.025, 0.053):
                    b.step_sim(dt)
            for key in ("cmd_vel", "target_vel", "pose", "orbit_params"):
                self.assertEqual(a.get_state()[key], b.get_state()[key])

    def test_orbit_preserves_forward_target_through_ramp_and_saturation(self):
        b = self.base
        b.set_wheels("mecanum")
        b.set_preset("agile_omni")
        b.command_vel(0.2, 0.1, 0.4)
        b.step_sim(0.2)
        for radius, direction in ((0.8, 1), (0.1, -1)):
            pose = b.get_state()["pose"]
            cx = pose["x"] + radius * math.cos(pose["yaw"])
            cy = pose["y"] + radius * math.sin(pose["yaw"])
            state = b.set_drive_mode("orbit_target", radius_m=radius, direction=direction)
            self.assertAlmostEqual(state["target_vel"]["vy"], direction * min(0.25, 1.4 * radius))
            for _ in range(300):
                b.step_sim(0.02)
                state = b.get_state()
                cmd, pose = state["cmd_vel"], state["pose"]
                self.assertEqual(cmd["vx"], 0)
                self.assertGreater(direction * cmd["vy"], 0)
                self.assertAlmostEqual(cmd["vy"], -cmd["wz"] * radius)
                self.assertAlmostEqual(pose["x"] + radius * math.cos(pose["yaw"]), cx)
                self.assertAlmostEqual(pose["y"] + radius * math.sin(pose["yaw"]), cy)
            self.assertLess(direction * state["orbit_params"]["angle_rad"], 0)
            self.assertStopped(b.command_direction("stop"))

    def test_figure_eight_crosses_origin_and_draws_both_lobes(self):
        b = self.base
        b.set_preset("agile_omni")
        state = b.set_drive_mode("figure8_demo", radius_m=0.3, speed_mps=0.35)
        self.assertEqual(state["macro_name"], "figure8_demo")
        extrema = []
        for _ in range(260):
            b.step_sim()
            state = b.get_state()
            self.assertEqual(state["cmd_vel"]["vy"], 0)
            extrema.append(state["pose"]["y"])
        self.assertAlmostEqual(max(extrema), 0.6, places=3)
        self.assertAlmostEqual(min(extrema), -0.6, places=3)
        self.assertTrue(state["macro_running"])
        self.assertStopped(b.stop_macro())
        b.step_sim(1)
        self.assertEqual(b.get_state()["pose"], state["pose"])

    def test_square_patrol_turns_at_four_corners(self):
        b = self.base
        b.set_preset("agile_omni")
        b.set_drive_mode("square_patrol", radius_m=0.5, speed_mps=0.3)
        corners = []
        turning = False
        previous = STOP
        for _ in range(1000):
            b.step_sim(0.02)
            state = b.get_state()
            cmd, pose = state["cmd_vel"], state["pose"]
            self.assertEqual(cmd["vy"], 0)
            self.assertLessEqual(abs(cmd["vx"] - previous["vx"]), 0.020001)
            self.assertLessEqual(abs(cmd["wz"] - previous["wz"]), 0.040001)
            previous = cmd
            if cmd["wz"] and not turning:
                corners.append((round(pose["x"], 6), round(pose["y"], 6)))
            turning = bool(cmd["wz"])
            if len(corners) == 4 and not turning:
                break
        self.assertEqual(corners, [(0.5, 0), (0.5, 0.5), (0, 0.5), (0, 0)])
        self.assertAlmostEqual(pose["yaw"], 0)

    def test_estop_latched_across_configuration_changes(self):
        b = self.base
        b.set_drive_mode("square_patrol")
        b.step_sim(1)
        self.assertNotEqual(b.get_state()["cmd_vel"], STOP)
        state = b.estop()
        self.assertTrue(state["estop_active"])
        self.assertStopped(state)
        b.set_wheels("mecanum")
        b.set_preset("agile_omni")
        with self.assertRaisesRegex(ValueError, "急停"):
            b.command_direction("forward")
        with self.assertRaisesRegex(ValueError, "急停"):
            b.set_drive_mode("orbit_target")
        b.step_sim(1)
        self.assertFalse(b.clear_estop()["estop_active"])
        b.step_sim(1)
        self.assertStopped(b.get_state())
        self.assertEqual(b.get_state()["pose"], state["pose"])
        b.command_direction("forward")
        b.step_sim()
        self.assertGreater(b.get_state()["cmd_vel"]["vx"], 0)

    def test_trail_is_bounded_and_resettable(self):
        for _ in range(150):
            self.base.command_direction("forward")
            self.base.step_sim()
        state = self.base.get_state()
        self.assertEqual(len(state["trail"]), 120)
        self.assertEqual(state["trail"][-1], [state["pose"]["x"], 0])
        self.assertGreater(state["trail"][0][0], 0)
        reset = self.base.reset_pose()
        self.assertEqual(reset["pose"], ORIGIN)
        self.assertEqual(reset["trail"], [])

    def test_live_status_is_read_only_even_when_ready(self):
        b = ScoutBaseSDK("base_0", simulated=False)
        self.assertFalse(b.get_state()["connected"])
        b.update_live_status(dict(error_code=4, battery_voltage_v=28.0, can_ready=True))
        state = b.get_state()
        self.assertTrue(state["connected"])
        self.assertFalse(state["can_ready"])
        self.assertEqual(state["fault_code"], 4)
        self.assertEqual(state["fault_bits"], ["遥控信号丢失保护"])
        self.assertEqual(state["battery_voltage_v"], 28.0)
        b.update_live_status(dict(fault_code=0, fault_bits=[], can_ready=True))
        self.assertTrue(b.get_state()["can_ready"])
        with self.assertRaises(PermissionError):
            b.command_vel(0.1, 0, 0, execute=True)
        with self.assertRaises(PermissionError):
            b.command_direction("forward", execute=True)
        self.assertStopped(b.get_state())
        b.update_live_status(dict(vehicle_state=0, control_mode=1, error_code=0))
        self.assertTrue(b.get_state()["can_ready"])
        b.update_live_status(dict(vehicle_state=0, control_mode=0, error_code=0))
        self.assertFalse(b.get_state()["can_ready"])

    def test_reject_invalid_parameters(self):
        b = self.base
        b.set_wheels("mecanum")
        for bad in (0, -1, True, math.nan, math.inf, "1"):
            with self.assertRaises(ValueError):
                b.set_drive_mode("orbit_target", radius_m=bad)
            with self.assertRaises(ValueError):
                b.set_drive_mode("square_patrol", speed_mps=bad)
        for bad in (0, 2, True, 0.5):
            with self.assertRaises(ValueError):
                b.set_drive_mode("orbit_target", direction=bad)
        for method, args in (
            (b.set_drive_mode, ("unknown",)), (b.command_direction, ("up",)),
            (b.set_preset, ("other",)), (b.set_wheels, ("other",)),
            (b.command_direction, ("forward", -1)), (b.command_vel, (math.nan, 0, 0)),
            (b.step_sim, (-1,)), (b.step_sim, (math.inf,)),
        ):
            with self.assertRaises(ValueError):
                method(*args)
        self.assertStopped(b.get_state())


if __name__ == "__main__":
    unittest.main()
