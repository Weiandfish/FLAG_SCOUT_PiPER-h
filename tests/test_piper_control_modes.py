"""SIMULATION_ONLY / 离线模型基准. No device fixtures or SDK imports."""

import csv
from dataclasses import replace
import io
import json
import math
import subprocess
import sys
import unittest

from deploy.agilex_tuning import piper_benchmark as bench
from deploy.agilex_tuning.piper_control_modes import (
    ZERO, CommandLimits, ControlMode, FirmwareProfile, JointGainProfile,
    PiperModeAdapterStub, TrajectoryProfiler, compute_external_impedance_torque,
    compute_mit_command,
)


def six(x):
    return (x,) * 6


class ControlMathTest(unittest.TestCase):
    def setUp(self):
        self.safe = JointGainProfile.safe_bringup()
        self.precise = JointGainProfile.precision_position()
        self.torque = JointGainProfile.compliant_torque()

    def test_presets_and_independent_gains(self):
        for preset in (self.safe, self.precise, self.torque):
            self.assertEqual(len(preset.kp), 6)
            self.assertEqual(len(preset.kd), 6)
            self.assertTrue(all(0 < d <= 5 for d in preset.kd))
        self.assertTrue(all(0 < a < b for a, b in zip(self.safe.kp, self.precise.kp)))
        self.assertEqual(self.torque.kp, ZERO)
        kp = [1, 2, 3, 4, 5, 6]
        custom = replace(self.safe, kp=kp)
        kp[0] = 0
        cmd = compute_mit_command(six(0.01), six(0.1), ZERO, six(0.05), six(0.1), custom)
        for i, tau in enumerate(cmd.tau_est):
            self.assertAlmostEqual(tau, 0.1 + (i + 1) * 0.01 + custom.kd[i] * 0.05)

    def test_gain_limits_and_damping_guard(self):
        for changes in (dict(kp=six(-1)), dict(kp=six(501)), dict(kd=six(5.1)),
                        dict(kd=six(-0.1)), dict(kp=six(math.inf)), dict(kd=six(math.nan)),
                        dict(kp=(1,) * 5), dict(kd=(1,) * 7)):
            with self.assertRaises(ValueError):
                replace(self.safe, **changes)
        for changes in (dict(kp=six(1)), dict(kd=(0,) + (1,) * 5)):
            with self.assertRaises(ValueError):
                replace(self.torque, **changes)
        with self.assertRaises(ValueError):
            replace(self.precise, mode=ControlMode.TORQUE_WITH_DAMPING)
        with self.assertRaises(ValueError):
            replace(self.precise, mode=ControlMode.IMPEDANCE_EXTERNAL)
        for cap in (0, -1, math.nan, math.inf, 20):
            with self.assertRaises(ValueError):
                CommandLimits(max_torque_nm=cap)

    def test_all_inputs_finite_and_complete(self):
        for bad in (six(math.nan), six(math.inf), six(-math.inf), ZERO[:-1], ZERO + (0,)):
            for i in range(5):
                args = [ZERO] * 5
                args[i] = bad
                with self.subTest(i=i, bad=bad), self.assertRaises(ValueError):
                    compute_mit_command(*args, self.safe)
        for q, dq in ((13, 0), (0, -46)):
            with self.assertRaises(ValueError):
                compute_mit_command(ZERO, ZERO, six(q), six(dq), ZERO, self.safe)

    def test_signed_saturation_bounds_the_returned_control_law(self):
        limits = CommandLimits(0.01, 0.25, 0.15)
        request = (100, -100) * 3
        q, v, kp, kd, ff, tau = compute_mit_command(
            request, request, ZERO, ZERO, request, self.precise, limits)
        for i, sign in enumerate((1, -1) * 3):
            self.assertEqual(q[i], sign * 0.01)
            self.assertEqual(v[i], sign * 0.25)
            self.assertLessEqual(abs(ff[i]), 0.15)
            self.assertEqual(tau[i], sign * 0.15)
            self.assertAlmostEqual(tau[i], kp[i] * q[i] + kd[i] * v[i] + ff[i])

    def test_slew_relative_to_last_command_and_feedback(self):
        cmd = compute_mit_command(six(0.5), ZERO, six(0.01), ZERO, ZERO, self.safe,
                                  previous_q_des=ZERO)
        self.assertEqual(cmd.q_des, six(0.02))
        with self.assertRaises(ValueError):
            compute_mit_command(ZERO, ZERO, six(0.2), ZERO, ZERO, self.safe,
                                previous_q_des=ZERO)

    def test_passive_torque_response(self):
        cmd = compute_mit_command(six(1), six(1), ZERO, six(0.25), ZERO, self.torque)
        self.assertEqual(cmd.kp, ZERO)
        self.assertEqual(cmd.dq_des, ZERO)
        self.assertEqual(cmd.tau_est, tuple(-0.25 * d for d in self.torque.kd))
        saturated = compute_mit_command(ZERO, ZERO, ZERO, six(-20), ZERO, self.torque)
        self.assertTrue(all(d > 0 for d in saturated.kd))
        self.assertEqual(saturated.tau_est, six(0.5))

    def test_hybrid_velocity_term_is_independent_of_kp(self):
        gains = replace(self.safe, kp=ZERO)
        cmd = compute_mit_command(ZERO, six(0.1), ZERO, ZERO, ZERO, gains)
        self.assertEqual(cmd.tau_est, tuple(0.1 * d for d in gains.kd))

    def test_impedance_with_gravity_and_limits(self):
        def gravity(q):
            self.assertEqual(q, six(0.1))
            return (0.01, 5, -5, 0, 0, 0)

        ff = compute_external_impedance_torque(six(0.2), ZERO, six(0.1), six(0.2),
                                               six(2), six(0.5), gravity_fn=gravity)
        self.assertAlmostEqual(ff[0], 0.11)
        self.assertEqual(ff[1:3], (0.5, -0.5))
        self.assertAlmostEqual(ff[3], 0.1)
        with self.assertRaises(ValueError):
            compute_external_impedance_torque(ZERO, ZERO, ZERO, ZERO, ZERO, six(-1))
        with self.assertRaises(ValueError):
            compute_external_impedance_torque(ZERO, ZERO, ZERO, ZERO, ZERO, ZERO,
                                              gravity_fn=lambda q: six(math.nan))

    def test_quintic_endpoints_monotonicity_and_speed(self):
        goal = (1, -2, 0.5, 0, 0, 0)
        planner = TrajectoryProfiler(ZERO, goal, 0.1, 0.5)
        self.assertAlmostEqual(planner.duration_s, 7.5)
        self.assertEqual(planner.sample(-1), (ZERO, ZERO))
        self.assertEqual(planner.sample(0), (ZERO, ZERO))
        self.assertEqual(planner.sample(7.5), (goal, ZERO))
        self.assertEqual(planner.sample(8), (goal, ZERO))
        self.assertAlmostEqual(planner.sample(3.75)[1][1], -0.5)
        prev = ZERO
        for n in range(101):
            pos, vel = planner.sample(n * 7.5 / 100)
            self.assertGreaterEqual(pos[0], prev[0])
            self.assertLessEqual(pos[1], prev[1])
            self.assertLessEqual(max(map(abs, vel)), 0.5 + 1e-12)
            prev = pos
        with self.assertRaises(ValueError):
            TrajectoryProfiler(ZERO, goal, 1, 0)
        with self.assertRaises(ValueError):
            planner.sample(math.nan)


class ModeTest(unittest.TestCase):
    def test_all_modes_and_previews(self):
        expected = {
            "STANDBY": "ModeCtrl", "POSITION_J": "JointCtrl", "POSITION_P": "EndPoseCtrl",
            "POSITION_L": "EndPoseCtrl", "MIT_HYBRID": "JointMitCtrl",
            "TORQUE_WITH_DAMPING": "JointMitCtrl", "IMPEDANCE_EXTERNAL": "JointMitCtrl",
            "GRIPPER_POS_FORCE": "GripperCtrl_V3",
        }
        self.assertEqual(set(ControlMode.__members__), set(expected))
        stub = PiperModeAdapterStub()
        for mode in ControlMode:
            plan = stub.preview(mode)
            self.assertTrue(plan["preview_only"])
            self.assertEqual(plan["interface"], "C_PiperInterface_V3")
            steps = plan["steps"]
            self.assertEqual(steps[0]["ctrl_mode"], 0)
            states = ["Standby"]
            if mode != ControlMode.STANDBY:
                states += ["ZeroCheck", "EnableCheck", "ModeSwitch", "Stream"]
            self.assertEqual([s["state"] for s in steps], states)
            self.assertEqual(steps[-1]["calls"], (expected[mode.name],))
            if expected[mode.name] == "JointMitCtrl":
                self.assertEqual(steps[-2]["move_mode"], 0x06)
                self.assertEqual(steps[-2]["is_mit_mode"], 0xAD)
                self.assertEqual(steps[-1]["motor_num"], tuple(range(1, 7)))
            if mode.name.startswith("POSITION_"):
                self.assertEqual(steps[-2]["move_mode"], "PJL".index(mode.name[-1]))
            if mode == ControlMode.GRIPPER_POS_FORCE:
                self.assertEqual(steps[-1]["set_zero"], "blocked")
            with self.assertRaises(RuntimeError):
                stub.execute(plan)

    def test_refuse_skipped_reordered_or_incompatible_steps(self):
        stub = PiperModeAdapterStub()
        for bad in ((), ("Stream",), stub.ORDER[1:], stub.ORDER[::-1],
                    ("Standby", "EnableCheck", "ZeroCheck", "ModeSwitch", "Stream")):
            with self.assertRaises(ValueError):
                stub.preview(ControlMode.POSITION_J, sequence=bad)
        for speed in (-1, 101, math.nan, True):
            with self.assertRaises(ValueError):
                stub.preview(ControlMode.POSITION_J, move_spd_rate_ctrl=speed)
        for mode in (ControlMode.TORQUE_WITH_DAMPING, ControlMode.IMPEDANCE_EXTERNAL):
            with self.assertRaises(ValueError):
                stub.preview(mode, profile=JointGainProfile.safe_bringup())
        with self.assertRaises(RuntimeError):
            stub.execute()

    def test_firmware_allowlist(self):
        fw = FirmwareProfile()
        self.assertEqual((fw.version, fw.feedback_hz, fw.recommended_cmd_hz), ("S-V1.9-1", 200, 100))
        self.assertEqual(fw.mit_encoding, "12bit_no_crc_verify_on_rig")
        for change in (dict(version="S-V1.8-7"), dict(version="unknown"),
                       dict(sdk_interface="C_PiperInterface_V2"), dict(move_mode_mit=0x04),
                       dict(mit_encoding="legacy_crc")):
            with self.assertRaises(ValueError):
                PiperModeAdapterStub(replace(fw, **change)).preview(ControlMode.MIT_HYBRID)

    def test_failed_checks_block_switch_and_success_still_cannot_execute(self):
        stub = PiperModeAdapterStub()
        for mode in ControlMode:
            if mode == ControlMode.STANDBY:
                continue
            with self.assertRaisesRegex(ValueError, "ZeroCheck"):
                stub.preview(mode, zero_ok=False, enable_ok=False)
            with self.assertRaisesRegex(ValueError, "EnableCheck"):
                stub.preview(mode, zero_ok=True, enable_ok=False)
            plan = stub.preview(mode, zero_ok=True, enable_ok=True)
            with self.assertRaises(RuntimeError):
                stub.execute(plan)


class BenchmarkTest(unittest.TestCase):
    def test_csv_reader_descending_step_hand_calculated(self):
        # Synthetic future CSV format. Downward step from 2 to 1, 10% undershoot.
        log = io.StringIO("t,q_des,q_cur,dq_cur,tau_est\n"
                          "5,1,2,0,-0.2\n6,1,1.5,1,0\n7,1,0.9,4,0.4\n"
                          "8,1,1,9,0\n9,1,1,16,0\n")
        result = bench.evaluate_log(csv.DictReader(log))
        self.assertAlmostEqual(result["rise_time_10_90_s"], 1 + 2 / 3 - 0.2)
        self.assertEqual(result["settling_time_2pct_s"], 3)
        self.assertAlmostEqual(result["overshoot_pct"], 10)
        self.assertEqual(result["steady_state_err_rad"], 0)
        self.assertAlmostEqual(result["tracking_rmse_rad"], math.sqrt(1.26 / 5))
        self.assertEqual(result["peak_torque_nm"], 0.4)
        self.assertEqual(result["max_jerk"], 2)

    def test_irregular_times_and_unsettled_response(self):
        rows = [dict(t=t, q_des=1, q_cur=0.1 * t, dq_cur=t*t, tau_est=0) for t in (0, 1, 3)]
        result = bench.evaluate_log(rows)
        self.assertIsNone(result["rise_time_10_90_s"])
        self.assertIsNone(result["settling_time_2pct_s"])
        self.assertEqual(result["max_jerk"], 2)
        for bad in ([], [{}], rows[:2], rows[::-1], rows + rows[-1:], rows + [dict(rows[-1], t=math.nan)]):
            with self.assertRaises(ValueError):
                bench.evaluate_log(bad)

    def test_settling_includes_boundary_but_restarts_after_excursion(self):
        rows = [dict(t=t, q_des=1, q_cur=q, dq_cur=0, tau_est=0)
                for t, q in enumerate((0, 1, 1.021, 1.02, 0.98))]
        self.assertEqual(bench.evaluate_log(rows)["settling_time_2pct_s"], 3)

    def test_comparisons_and_json_cli(self):
        raw = subprocess.check_output(
            [sys.executable, "-B", "-m", "deploy.agilex_tuning.piper_benchmark", "--json"],
            text=True)
        report = json.loads(raw)
        self.assertEqual(report["label"], "SIMULATION_ONLY / 离线模型基准")
        self.assertEqual(report["model"], "SYNTHETIC_2ND_ORDER_MODEL")
        self.assertEqual(report, bench.run_benchmark())
        table = {(r["case"], r["hz"]): r for r in report["results"]}
        self.assertEqual(len(table), 6)
        for row in table.values():
            self.assertLessEqual(row["peak_torque_nm"], 0.5)
            self.assertEqual(row["delay_ms"], 1000 / row["hz"])
            for metric in ("steady_state_err_rad", "tracking_rmse_rad", "peak_torque_nm", "max_jerk"):
                self.assertTrue(math.isfinite(row[metric]))
        fast = table["precision_position", 100]
        self.assertLess(fast["rise_time_10_90_s"], table["safe_bringup", 100]["rise_time_10_90_s"])
        self.assertLess(table["precision_quintic", 100]["max_jerk"], fast["max_jerk"])
        self.assertNotEqual(table["precision_position", 200]["tracking_rmse_rad"],
                            fast["tracking_rmse_rad"])
        free = table["compliant_torque", 100]
        spring = table["external_impedance", 100]
        self.assertIsNone(free["settling_time_2pct_s"])
        self.assertIsNone(free["rise_time_10_90_s"])
        self.assertGreater(spring["settling_time_2pct_s"], 0)
        self.assertGreater(free["peak_displacement_rad"], spring["peak_displacement_rad"])
        self.assertLess(spring["steady_state_err_rad"], 1e-6)


if __name__ == "__main__":
    unittest.main()
