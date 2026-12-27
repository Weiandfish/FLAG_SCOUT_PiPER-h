"""Offline tests only. No robot transport, SDK or live control imports."""
import math
import subprocess
import sys
import unittest
from pathlib import Path

from deploy.robot_studio.kinematics import PIPER_H_LIMITS_DEG, fk_piper_h
from deploy.robot_studio.sim_dynamics import (
    SIMULATION_ONLY, PiPERHDynamicsPlant, compare_drag_feel, evaluate_drag_feel,
)


ZERO = [0.] * 6


class DynamicsTests(unittest.TestCase):
    def test_uncompensated_falls_and_perfect_hold_is_stable(self):
        free, held = PiPERHDynamicsPlant(), PiPERHDynamicsPlant()
        start = held.q[:]
        for _ in range(400):
            free.step(ZERO)
            held.step(held.gravity_torque_nm(held.q))
        self.assertGreater(max(abs(a-b) for a, b in zip(start, free.q)), math.radians(20))
        # Cold start queues zero for one tick before the first command.
        self.assertLess(max(abs(a-b) for a, b in zip(start, held.q)), math.radians(.25))
        self.assertEqual(held.dq, ZERO)

    def test_gravity_matches_independent_potential_gradient(self):
        def energy(q):
            fk = fk_piper_h(list(map(math.degrees, q)))
            links = fk["link_positions_mm"]
            elbow, wrist, flange = [links[i][2]/1000 for i in (3, 4, 6)]
            tool = flange + .055*(flange-wrist)/.091
            return 9.81*(.72*(.123 + .45*(elbow-.123)) + .50*(elbow + .48*(wrist-elbow))
                         + .27*(wrist+flange)/2 + .65*tool)

        plant = PiPERHDynamicsPlant()
        unloaded = PiPERHDynamicsPlant(gripper_kg=0)
        loaded_g = plant.gravity_torque_nm(plant.q)
        empty_g = unloaded.gravity_torque_nm(plant.q)
        for i in (1, 2, 4):
            self.assertGreater(abs(loaded_g[i] - empty_g[i]), .3)
        for q in (plant.q, list(map(math.radians, [30, 60, -110, 53, -30, 60]))):
            for i, torque in enumerate(plant.gravity_torque_nm(q)):
                plus, minus = q[:], q[:]
                plus[i] += 1e-6
                minus[i] -= 1e-6
                self.assertAlmostEqual(torque, (energy(plus)-energy(minus))/2e-6, places=6)

    def test_friction_opposes_motion_and_holds_below_breakaway(self):
        plant = PiPERHDynamicsPlant()
        self.assertEqual(plant.friction_torque_nm(ZERO), ZERO)
        for sign in (-1, 1):
            slow = plant.friction_torque_nm([sign*.01]*6)
            fast = plant.friction_torque_nm([sign]*6)
            for a, b in zip(slow, fast):
                self.assertLess(a*sign, 0)
                self.assertGreater(abs(b), abs(a))
        plant.step(ZERO, external_hand_torque_nm=[.99*plant.coulomb[0]] + ZERO[1:])
        self.assertEqual(plant.dq[0], 0.)

    def test_one_cycle_delay_and_immediate_hand_input(self):
        plant = PiPERHDynamicsPlant()
        cmd = [1.] + ZERO[1:]
        plant.step(cmd, external_hand_torque_nm=ZERO[:-1] + [.2])
        self.assertEqual(plant.dq[0], 0.)
        self.assertGreater(plant.dq[5], 0.)
        cmd[0] = 0.
        q, dq = plant.step(ZERO)
        self.assertAlmostEqual(dq[0], .005*(1.-plant.coulomb[0])/plant.inertia[0])
        self.assertAlmostEqual(q[0], .005*dq[0])
        plant.step(ZERO)
        self.assertLess(plant.dq[0], dq[0])

    def test_elastic_buffer_and_hard_limits(self):
        bounds = [tuple(map(math.radians, pair)) for pair in PIPER_H_LIMITS_DEG]
        for sign in (-1, 1):
            plant = PiPERHDynamicsPlant()
            edge = [pair[int(sign > 0)] for pair in bounds]
            plant.q = [x - sign*math.radians(1) for x in edge]
            push = plant.gravity_torque_nm(plant.q)
            push[0] += sign*1.2*plant.coulomb[0]
            plant.step(ZERO, external_hand_torque_nm=push)
            self.assertEqual(plant.dq[0], 0.)  # bumper adds resistance
            for _ in range(50):
                plant.step([sign*15.]*6)
                for x, (lo, hi) in zip(plant.q, bounds):
                    self.assertTrue(lo <= x <= hi)
            self.assertEqual(plant.q, edge)
            self.assertEqual(plant.dq, ZERO)

    def test_static_samples_are_repeatable_and_non_mutating(self):
        plant = PiPERHDynamicsPlant()
        poses = [[0, 30, -50, 25, 15, 0], [0, 80, -65, 0, -30, 0]]
        before = plant.q[:], plant.dq[:]
        exact = plant.measure_static_samples(poses, noise_nm=0.)
        for pose, sample in zip(poses, exact):
            self.assertEqual(sample["source"], SIMULATION_ONLY)
            self.assertEqual(sample["joints_deg"], pose)
            self.assertEqual(sample["torques_nm"], plant.gravity_torque_nm(list(map(math.radians, pose))))
        noisy = plant.measure_static_samples(poses)
        self.assertEqual(noisy, plant.measure_static_samples(poses, seed=7))
        self.assertNotEqual(noisy, exact)
        self.assertNotEqual(noisy, plant.measure_static_samples(poses, seed=8))
        self.assertEqual(before, (plant.q, plant.dq))

    def test_invalid_inputs_rejected(self):
        plant = PiPERHDynamicsPlant()
        for dt in (0., -1., math.nan):
            with self.assertRaises(ValueError):
                plant.step(ZERO, dt=dt)
        with self.assertRaises(ValueError):
            plant.step([math.inf]*6)
        with self.assertRaises(ValueError):
            plant.step(ZERO, external_hand_torque_nm=[0.]*5)
        with self.assertRaises(ValueError):
            plant.measure_static_samples([ZERO], noise_nm=-1.)


class DragTests(unittest.TestCase):
    def test_primed_hold_and_chatter_detection(self):
        plant = PiPERHDynamicsPlant()
        before = plant.q[:], plant.dq[:]
        held = evaluate_drag_feel(plant, plant.gravity_torque_nm, None)
        self.assertEqual(held["hover_drift_deg"], 0.)
        self.assertEqual(held["oscillation_peak_rad_s"], 0.)
        # Delayed, excessively strong opposing feedback causes sign reversals.
        unstable = evaluate_drag_feel(plant, plant.gravity_torque_nm,
                                      lambda dq: [-1.5*math.tanh(200*v) for v in dq])
        self.assertGreater(unstable["oscillation_peak_rad_s"], .1)
        self.assertEqual(before, (plant.q, plant.dq))

    def test_monotonic_improvement(self):
        results = list(compare_drag_feel().values())
        self.assertEqual(len(results), 3)
        for result in results:
            self.assertEqual(result["source"], SIMULATION_ONLY)
            pushes = result["breakaway_by_joint_nm"]
            self.assertEqual(set(pushes), {"J2", "J3", "J5"})
            self.assertTrue(all(0 < v < 16 for v in pushes.values()))
            self.assertEqual(result["breakaway_hand_torque_nm"], max(pushes.values()))
        for worse, better in zip(results, results[1:]):
            for key in ("hover_drift_deg", "breakaway_hand_torque_nm"):
                self.assertGreater(worse[key], better[key])
            for joint in ("J2", "J3", "J5"):
                self.assertGreater(worse["breakaway_by_joint_nm"][joint],
                                   better["breakaway_by_joint_nm"][joint])
        self.assertLess(results[-1]["oscillation_peak_rad_s"], .01)

    def test_additional_release_poses(self):
        poses = ([0, 35, -40, 10, -15, 0], [10, 80, -110, 35, 25, 0],
                 [-45, 105, -90, -20, 15, 30], [0, 30, -100, 25, -30, 0])
        for pose in poses:
            with self.subTest(pose=pose):
                base, approx, calibrated = compare_drag_feel(list(map(math.radians, pose))).values()
                # Ties in drift are possible at hard stops or within stiction.
                self.assertLessEqual(calibrated["hover_drift_deg"], approx["hover_drift_deg"])
                self.assertLess(calibrated["hover_drift_deg"], base["hover_drift_deg"])
                self.assertLess(calibrated["breakaway_hand_torque_nm"], approx["breakaway_hand_torque_nm"])
                self.assertLess(calibrated["oscillation_peak_rad_s"], .01)

    def test_compare_cli(self):
        run = subprocess.run([sys.executable, "-B", "-m", "deploy.robot_studio.sim_dynamics", "--compare"],
                             cwd=Path(__file__).resolve().parents[1], capture_output=True,
                             text=True, timeout=20)
        self.assertEqual(run.returncode, 0, run.stderr)
        for label in (SIMULATION_ONLY, "未补偿 (旧版默认)", "仅近似重补", "标定重补 + 平滑摩擦补偿"):
            self.assertIn(label, run.stdout)
        self.assertEqual(run.stdout.count("%"), 6)
        self.assertNotRegex(run.stdout.lower(), r"nan|inf")


if __name__ == "__main__":
    unittest.main()
